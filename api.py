
"""REST API для планировщика полётов."""

import json 
import os 

from dotenv import load_dotenv 

load_dotenv ()
from datetime import datetime 
from pathlib import Path 
from tempfile import NamedTemporaryFile 
from typing import List 

from fastapi import FastAPI ,File ,Form ,UploadFile ,HTTPException 
from fastapi .responses import FileResponse 
from fastapi .staticfiles import StaticFiles 
from fastapi .middleware .cors import CORSMiddleware 
from pydantic import BaseModel ,Field 
import yaml 

from src .io .geojson_loader import load_polygon ,load_features 
from src .io .kml_loader import load_polygon_from_kml ,load_features_from_kml 
from src .io .dem import DEM 
from src .models import (
Camera ,
MissionConfig ,
NoFlyZone ,
Obstacle ,
LandingSite ,
UavModel ,
)
from src .planner .mission_builder import build_plan 
from src .validation .constraints import validate_plan 
from src .export .geojson_exporter import plan_to_geojson 
from src .export .kml_exporter import plan_to_kml 
from lxml import etree 

app =FastAPI (
title ="ГК Геоскан — планировщик полётов БВС",
description ="Строит маршруты группы БВС для площадной съёмки",
version ="0.1.0",
)

app .add_middleware (
CORSMiddleware ,
allow_origins =["*"],
allow_methods =["*"],
allow_headers =["*"],
)

app .mount ("/static",StaticFiles (directory ="web/static"),name ="static")

@app .get ("/")
def root ():
    return FileResponse ("web/static/index.html")

class PlanRequest (BaseModel ):
    mission :MissionConfig 
    camera :Camera 
    uavs :List [UavModel ]
    start_time :datetime 
    dem_path :str |None =None 
    output_mode :str ="min_time"

def _save_temp (file :UploadFile )->str :
    suffix =Path (file .filename or "tmp").suffix 
    data =file .file .read ()
    with NamedTemporaryFile (delete =False ,suffix =suffix )as f :
        f .write (data )
        return f .name 

def _load_features_generic (path :str )->List [dict ]:
    if path .lower ().endswith (".kml"):
        return load_features_from_kml (path )
    return load_features (path )

def _load_polygon_generic (path :str ):
    if path .lower ().endswith (".kml"):
        return load_polygon_from_kml (path )
    return load_polygon (path )

@app .post ("/plan")
def plan_mission (
zone :UploadFile =File (...,description ="KML/GeoJSON зоны съёмки"),
no_fly :UploadFile =File (None ,description ="KML/GeoJSON запретных зон"),
obstacles :UploadFile =File (None ,description ="KML/GeoJSON высотных препятствий"),
landing :UploadFile =File (...,description ="KML/GeoJSON точек взлёта/посадки"),
dem :UploadFile =File (None ,description ="Цифровая модель рельефа GeoTIFF"),
mission :str =Form ('{"survey_kind":"rgb","gsd_m":0.05,"overlap_along":0.7,"wind_direction_deg":90,"wind_speed_mps":5,"transit_altitude_m":250,"reserve_energy_ratio":0.2,"turnaround_buffer_m":100,"mode":"min_time"}'),
camera :str =Form ('{"name":"test","focal_length_mm":35,"sensor_width_mm":36,"sensor_height_mm":24,"image_width_px":9504,"image_height_px":6336}'),
uavs :str =Form ('[{"name":"uav1","uav_type":"multirotor","speed_mps":12,"max_flight_time_s":2400,"energy_wh":300,"power_w":450}]'),
start_time :str =Form ("2026-09-18T08:00:00"),
dem_path :str |None =Form (None ),
):
    """Построить план миссии по загруженным файлам."""
    try :
        cfg =MissionConfig .model_validate_json (mission )
        cam =Camera .model_validate_json (camera )
        fleet =[UavModel .model_validate (u )for u in json .loads (uavs )]
        t0 =datetime .fromisoformat (start_time )
    except Exception as e :
        raise HTTPException (status_code =422 ,detail =str (e ))

    zone_path =_save_temp (zone )
    zone_geom =_load_polygon_generic (zone_path )

    nf =[]
    if no_fly :
        for f in _load_features_generic (_save_temp (no_fly )):
            p =f .get ("properties",{})
            nf .append (NoFlyZone (
            name =p .get ("name",""),
            geometry =f ["geometry"],
            altitude_min_m =p .get ("altitude_min_m"),
            altitude_max_m =p .get ("altitude_max_m"),
            time_start =p .get ("time_start"),
            time_end =p .get ("time_end"),
            ))

    obs =[]
    if obstacles :
        for f in _load_features_generic (_save_temp (obstacles )):
            p =f .get ("properties",{})
            obs .append (Obstacle (
            name =p .get ("name",""),
            geometry =f ["geometry"],
            height_m =float (p .get ("height_m",0 )),
            buffer_m =float (p .get ("buffer_m",30.0 )),
            ))

    landings =[]
    for f in _load_features_generic (_save_temp (landing )):
        p =f .get ("properties",{})
        landings .append (LandingSite (
        name =p .get ("name",""),
        geometry =f ["geometry"],
        is_primary =bool (p .get ("is_primary",True )),
        ))

    dem_path =_save_temp (dem )if dem else None 
    dem =DEM (dem_path )
    try :
        plan =build_plan (zone_geom ,nf ,obs ,landings ,fleet ,cam ,cfg ,dem ,t0 )
    except ValueError as exc :
        message =str (exc )
        raise HTTPException (status_code =400 ,detail ={
        "errors":[message ],"warnings":[],"violations":[message ],
        })from exc 
    ok ,errors =validate_plan (plan ,nf ,obs ,landings ,fleet ,cfg .reserve_energy_ratio ,dem ,cfg .planning_vertical_m ())
    if not ok and cfg .mode =="min_time":

        from src .planner .scheduler import schedule_flights 
        plan .flights =schedule_flights (plan .flights ,"min_flight_time",t0 )
        ok ,errors =validate_plan (plan ,nf ,obs ,landings ,fleet ,cfg .reserve_energy_ratio ,dem ,cfg .planning_vertical_m ())
        if ok :
            plan .warnings .append (
            "План переведён в последовательный режим: параллельная схема "
            "давала опасные сближения БВС."
            )
            plan .analytics .total_time_s =max (
            (f .start_time -t0 ).total_seconds ()+f .duration_s for f in plan .flights 
            )
    if not ok :
        raise HTTPException (status_code =400 ,detail ={
        "errors":errors ,
        "warnings":plan .warnings ,
        "violations":errors ,
        "recommendation":(
        "Увеличьте число БВС или точек посадки, выберите модели с большей "
        "дальностью, уменьшите зону/GSD или снизите резерв энергии."
        ),
        })

    return {
    "analytics":plan .analytics .model_dump (),
    "warnings":plan .warnings ,
    "flights":[f .model_dump ()for f in plan .flights ],
    "geojson":plan_to_geojson (plan ),
    }

@app .get ("/health")
def health ():
    return {"status":"ok"}

@app .get ("/config")
def config ():
    """Публичная конфигурация фронтенда (например, Cesium ion token)."""
    return {"cesiumToken":os .getenv ("CESIUM_ION_TOKEN","")}

if __name__ =="__main__":
    import uvicorn 
    uvicorn .run (app ,host ="0.0.0.0",port =8000 )
