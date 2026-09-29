from datetime import datetime 
from typing import Any ,Dict ,List 

from src .models import Plan ,Flight ,FlightSegment ,SegmentKind 

def _segment_to_feature (flight :Flight ,seg :FlightSegment ,idx :int )->Dict [str ,Any ]:
    coords =[[wp .lon ,wp .lat ,wp .alt ]for wp in seg .waypoints ]
    return {
    "type":"Feature",
    "properties":{
    "uav":flight .uav_name ,
    "uav_id":flight .uav_id ,
    "uav_model":flight .uav_model ,
    "uav_type":flight .uav_type .value ,
    "segment_index":idx ,
    "segment_kind":seg .kind .value ,
    "duration_s":round (seg .duration_s ,2 ),
    "length_m":round (seg .length_m ,2 ),
    "turn_radius_m":seg .turn_radius_m ,
    "start_time":flight .start_time .isoformat (),
    "landing_site":flight .landing_site ,
    },
    "geometry":{
    "type":"LineString"if len (coords )>1 else "Point",
    "coordinates":coords ,
    },
    }

def plan_to_geojson (plan :Plan ,include_invalid :bool =True )->Dict [str ,Any ]:
    features :List [Dict [str ,Any ]]=[]
    for flight in plan .flights :
        if not flight .is_valid and not include_invalid :
            continue 
        for i ,seg in enumerate (flight .segments ):
            features .append (_segment_to_feature (flight ,seg ,i ))
    features .append ({
    "type":"Feature",
    "properties":plan .analytics .model_dump (),
    "geometry":{"type":"GeometryCollection","geometries":[]},
    })
    return {
    "type":"FeatureCollection",
    "features":features ,
    }
