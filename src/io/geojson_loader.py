import json 
from pathlib import Path 
from typing import Any ,Dict ,List ,Optional ,Tuple 

from shapely .geometry import shape ,Polygon ,MultiPolygon ,Point 

def _read_geojson (path :str )->Dict [str ,Any ]:
    with open (path ,"r",encoding ="utf-8")as f :
        return json .load (f )

def load_polygon (path :str )->Polygon :
    data =_read_geojson (path )
    geom =data .get ("geometry")or data .get ("features",[{}])[0 ].get ("geometry")
    if not geom :
        raise ValueError (f"Не найдена геометрия в {path }")
    shp =shape (geom )
    if shp .geom_type =="MultiPolygon":

        polys =list (shp .geoms )
        main =max (polys ,key =lambda p :p .area )
        return main 
    if shp .geom_type !="Polygon":
        raise ValueError (f"Ожидался Polygon/MultiPolygon, получено {shp .geom_type }")
    return shp 

def load_features (path :str )->List [Dict [str ,Any ]]:
    """Загружает все объекты GeoJSON как список {properties, geometry}."""
    data =_read_geojson (path )
    features =data .get ("features",[data ])if "features"in data else [data ]
    result =[]
    for f in features :
        if f .get ("geometry"):
            result .append ({
            "properties":f .get ("properties",{}),
            "geometry":f ["geometry"],
            })
    return result 

def load_points (path :str )->List [Tuple [str ,Point ,Dict ]]:
    feats =load_features (path )
    points =[]
    for f in feats :
        g =shape (f ["geometry"])
        if g .geom_type !="Point":
            continue 
        name =f ["properties"].get ("name",f"{g .x :.6f},{g .y :.6f}")
        points .append ((name ,g ,f ["properties"]))
    return points 
