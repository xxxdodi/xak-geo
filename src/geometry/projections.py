from math import floor ,radians ,sin ,cos ,sqrt ,atan2 
from typing import Tuple 

import numpy as np 
from pyproj import Transformer ,CRS 
from shapely .geometry import Point ,Polygon ,MultiPolygon ,shape ,mapping 
from shapely .ops import transform as shapely_transform 

class Projector :
    """Локальная метрическая проекция (UTM) для расчётов, WGS84 для ввода/вывода."""

    def __init__ (self ,center_lon :float ,center_lat :float ):
        self .center_lon =center_lon 
        self .center_lat =center_lat 
        zone =self ._utm_zone (center_lon )
        epsg =32600 +zone if center_lat >=0 else 32700 +zone 
        self .crs_wgs =CRS .from_epsg (4326 )
        self .crs_utm =CRS .from_epsg (epsg )
        self .to_m =Transformer .from_crs (self .crs_wgs ,self .crs_utm ,always_xy =True )
        self .to_deg =Transformer .from_crs (self .crs_utm ,self .crs_wgs ,always_xy =True )

    @staticmethod 
    def _utm_zone (lon :float )->int :
        return int (floor ((lon +180 )/6 )+1 )

    def project_point (self ,lon :float ,lat :float )->Tuple [float ,float ]:
        x ,y =self .to_m .transform (lon ,lat )
        return float (x ),float (y )

    def unproject_point (self ,x :float ,y :float )->Tuple [float ,float ]:
        lon ,lat =self .to_deg .transform (x ,y )
        return float (lon ),float (lat )

    def project_shape (self ,geom )->object :
        return shapely_transform (self .to_m .transform ,geom )

    def unproject_shape (self ,geom )->object :
        return shapely_transform (self .to_deg .transform ,geom )

    def project_geojson (self ,geojson :dict )->object :
        return self .project_shape (shape (geojson ))

    def unproject_geojson (self ,geom )->dict :
        return mapping (geom )

    @staticmethod 
    def haversine_m (lon1 :float ,lat1 :float ,lon2 :float ,lat2 :float )->float :
        R =6371000.0 
        phi1 ,phi2 =radians (lat1 ),radians (lat2 )
        dphi =radians (lat2 -lat1 )
        dlambda =radians (lon2 -lon1 )
        a =sin (dphi /2 )**2 +cos (phi1 )*cos (phi2 )*sin (dlambda /2 )**2 
        c =2 *atan2 (sqrt (a ),sqrt (1 -a ))
        return R *c 
