from functools import lru_cache 
from pathlib import Path 
from typing import Optional ,List ,Tuple 

import numpy as np 
import rasterio 
from rasterio .sample import sample_gen 

class DEM :
    """Доступ к цифровой модели рельефа (GeoTIFF). При отсутствии — плоская поверхность.
    Кэширует запросы высот по координатам.
    """

    def __init__ (self ,path :Optional [str ]=None ):
        self .path =path 
        self ._dataset =None 
        if path :
            p =Path (path )
            if p .exists ():
                self ._dataset =rasterio .open (path )

    def elevation_m (self ,lon :float ,lat :float )->float :
        if self ._dataset is None :
            return 0.0 
        try :
            vals =list (sample_gen (self ._dataset ,[(lon ,lat )]))
            val =vals [0 ][0 ]
            if val is None or np .isnan (val ):
                return 0.0 
            return float (val )
        except Exception :
            return 0.0 

    @lru_cache (maxsize =8192 )
    def elevation_m_cached (self ,lon :float ,lat :float )->float :
        return self .elevation_m (lon ,lat )

    def sample_line (self ,points :List [Tuple [float ,float ]],step_m :float =25.0 )->List [dict ]:
        """Растровая выборка высот по ломаной с заданным шагом (м).
        points — список (lon, lat).
        """
        if not points :
            return []
        result =[{"point":points [0 ],"elevation":self .elevation_m_cached (*points [0 ])}]
        for i in range (len (points )-1 ):
            lon0 ,lat0 =points [i ]
            lon1 ,lat1 =points [i +1 ]
            n =max (1 ,int (self ._haversine_m (lon0 ,lat0 ,lon1 ,lat1 )/step_m ))
            for k in range (1 ,n +1 ):
                ratio =k /n 
                lon =lon0 +ratio *(lon1 -lon0 )
                lat =lat0 +ratio *(lat1 -lat0 )
                result .append ({"point":(lon ,lat ),"elevation":self .elevation_m_cached (lon ,lat )})
        return result 

    @staticmethod 
    def _haversine_m (lon1 :float ,lat1 :float ,lon2 :float ,lat2 :float )->float :
        from math import radians ,sin ,cos ,sqrt ,atan2 
        R =6371000.0 
        phi1 ,phi2 =radians (lat1 ),radians (lat2 )
        dphi =radians (lat2 -lat1 )
        dlambda =radians (lon2 -lon1 )
        a =sin (dphi /2 )**2 +cos (phi1 )*cos (phi2 )*sin (dlambda /2 )**2 
        c =2 *atan2 (sqrt (a ),sqrt (1 -a ))
        return R *c 
