import json 
import sys 
from datetime import datetime 
from pathlib import Path 
from typing import List 

import click 
import yaml 
from lxml import etree 

from src .io .geojson_loader import load_polygon ,load_features 
from src .io .kml_loader import load_polygon_from_kml ,load_features_from_kml 
from src .io .dem import DEM 
from src .models import Camera ,MissionConfig ,NoFlyZone ,Obstacle ,LandingSite ,UavModel 
from src .planner .mission_builder import build_plan 
from src .validation .constraints import validate_plan 
from src .export .geojson_exporter import plan_to_geojson 
from src .export .kml_exporter import plan_to_kml 

def _load_polygon (p :str ):
    if p .lower ().endswith (".kml"):
        return load_polygon_from_kml (p )
    return load_polygon (p )

def _load_features (p :str )->List [dict ]:
    if p .lower ().endswith (".kml"):
        return load_features_from_kml (p )
    return load_features (p )

def _load_no_fly_zones (p :str )->List [NoFlyZone ]:
    zones =[]
    for f in _load_features (p ):
        props =f .get ("properties",{})
        zones .append (NoFlyZone (
        name =props .get ("name",""),
        geometry =f ["geometry"],
        altitude_min_m =props .get ("altitude_min_m"),
        altitude_max_m =props .get ("altitude_max_m"),
        time_start =props .get ("time_start"),
        time_end =props .get ("time_end"),
        ))
    return zones 

def _load_obstacles (p :str )->List [Obstacle ]:
    obs =[]
    for f in _load_features (p ):
        props =f .get ("properties",{})
        obs .append (Obstacle (
        name =props .get ("name",""),
        geometry =f ["geometry"],
        height_m =float (props .get ("height_m",0 )),
        buffer_m =float (props .get ("buffer_m",30.0 )),
        ))
    return obs 

def _load_landing_sites (p :str )->List [LandingSite ]:
    sites =[]
    for f in _load_features (p ):
        props =f .get ("properties",{})
        sites .append (LandingSite (
        name =props .get ("name",""),
        geometry =f ["geometry"],
        is_primary =bool (props .get ("is_primary",True )),
        ))
    return sites 

def _load_config (path :str )->dict :
    with open (path ,"r",encoding ="utf-8")as f :
        cfg =yaml .safe_load (f )
    base =Path (path ).resolve ().parent .parent 
    for key in ("zone","no_fly_zones","obstacles","landing_sites","dem"):
        val =cfg .get (key )
        if val and not Path (val ).is_absolute ():
            cfg [key ]=str ((base /val ).resolve ())
    return cfg 

@click .command ()
@click .argument ("config",type =click .Path (exists =True ),default ="config/default.yaml")
@click .option ("--mode",type =click .Choice (["min_time","min_flight_time"],case_sensitive =False ))
@click .option ("--output-dir",type =click .Path (),help ="Папка для результатов")
def main (config :str ,mode :str ,output_dir :str ):
    cfg =_load_config (config )
    zone =_load_polygon (cfg ["zone"])
    no_fly =_load_no_fly_zones (cfg ["no_fly_zones"])if cfg .get ("no_fly_zones")else []
    obstacles =_load_obstacles (cfg ["obstacles"])if cfg .get ("obstacles")else []
    landing_sites =_load_landing_sites (cfg ["landing_sites"])if cfg .get ("landing_sites")else []
    dem =DEM (cfg .get ("dem"))

    mission_cfg =MissionConfig (**cfg ["mission"])
    if mode :
        mission_cfg .mode =mode 
    camera =Camera (**cfg ["camera"])
    uavs =[UavModel (**u )for u in cfg ["uavs"]]
    start_time =datetime .fromisoformat (cfg ["start_time"])

    click .echo (f"Зона: {zone .area :.6f} deg², моделей БВС: {len (uavs )}")
    click .echo (f"Режим: {mission_cfg .mode }, GSD: {mission_cfg .gsd_m } м/пикс")

    plan =build_plan (zone ,no_fly ,obstacles ,landing_sites ,uavs ,camera ,mission_cfg ,dem ,start_time )
    ok ,errors =validate_plan (plan ,no_fly ,obstacles ,landing_sites ,uavs ,mission_cfg .reserve_energy_ratio ,dem ,mission_cfg .planning_vertical_m ())
    if not ok and mission_cfg .mode =="min_time":
        from src .planner .scheduler import schedule_flights 
        plan .flights =schedule_flights (plan .flights ,"min_flight_time",start_time )
        ok ,errors =validate_plan (plan ,no_fly ,obstacles ,landing_sites ,uavs ,mission_cfg .reserve_energy_ratio ,dem ,mission_cfg .planning_vertical_m ())
        if ok :
            plan .warnings .append ("План переведён в последовательный режим после проверки конфликтов")
            plan .analytics .total_time_s =max (
                (f .start_time -start_time ).total_seconds ()+f .duration_s for f in plan .flights 
            )
    if not ok :
        click .secho ("НАЙДЕНЫ НАРУШЕНИЯ:",fg ="red")
        for e in errors :
            click .echo (f"  - {e }")
        sys .exit (1 )

    if plan .warnings :
        click .secho ("ПРЕДУПРЕЖДЕНИЯ:",fg ="yellow")
        for w in plan .warnings :
            click .echo (f"  - {w }")

    out_cfg =cfg .get ("output",{})
    out_base =Path (output_dir )if output_dir else Path (out_cfg .get ("geojson","output/mission.geojson")).parent 
    out_base .mkdir (parents =True ,exist_ok =True )
    geojson_path =out_base /Path (out_cfg .get ("geojson","mission.geojson")).name 
    kml_path =out_base /Path (out_cfg .get ("kml","mission.kml")).name 
    report_path =out_base /Path (out_cfg .get ("report","report.json")).name 

    with open (geojson_path ,"w",encoding ="utf-8")as f :
        json .dump (plan_to_geojson (plan ),f ,ensure_ascii =False ,indent =2 )
    with open (kml_path ,"wb")as f :
        f .write (etree .tostring (plan_to_kml (plan ),pretty_print =True ,xml_declaration =True ,encoding ="utf-8"))

    report ={
    "analytics":plan .analytics .model_dump (),
    "warnings":plan .warnings ,
    "flights":[
    {
    "uav_name":f .uav_name ,
    "uav_id":f .uav_id ,
    "uav_model":f .uav_model ,
    "uav_type":f .uav_type .value ,
    "start_time":f .start_time .isoformat (),
    "duration_min":round (f .duration_s /60.0 ,2 ),
    "length_km":round (f .length_m /1000.0 ,3 ),
    "energy_wh":round (f .energy_used_wh ,2 ),
    "reserve_percent":round (f .energy_reserve_ratio *100 ,1 ),
    "valid":f .is_valid ,
    "landing_site":f .landing_site ,
    }
    for f in plan .flights 
    ],
    }
    with open (report_path ,"w",encoding ="utf-8")as f :
        json .dump (report ,f ,ensure_ascii =False ,indent =2 )

    click .secho ("План построен успешно",fg ="green")
    click .echo (f"  Всего времени: {plan .analytics .total_time_s /60 :.1f} мин")
    click .echo (f"  Суммарный налёт: {plan .analytics .total_flight_time_s /60 :.1f} мин")
    click .echo (f"  Вылетов: {plan .analytics .num_flights }, БВС в плане: {plan .analytics .num_uavs } (задано {len (uavs )})")
    click .echo (f"  Длина маршрутов: {plan .analytics .total_length_m /1000 :.2f} км")
    click .echo (f"  GeoJSON: {geojson_path }")
    click .echo (f"  KML:     {kml_path }")
    click .echo (f"  Отчёт:   {report_path }")
