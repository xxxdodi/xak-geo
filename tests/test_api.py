import json 
from fastapi .testclient import TestClient 

from api import app 

client =TestClient (app )

def test_health ():
    resp =client .get ("/health")
    assert resp .status_code ==200 
    assert resp .json ()["status"]=="ok"

def test_plan_missing_zone ():
    resp =client .post ("/plan",data ={"start_time":"2026-09-18T08:00:00"})
    assert resp .status_code in (400 ,422 )

def test_plan_infeasible_altitude ():
    """API должен отклонять миссию, если БВС не подходит по высоте."""
    zone ={
    "type":"FeatureCollection",
    "features":[{
    "type":"Feature",
    "geometry":{
    "type":"Polygon",
    "coordinates":[[[30.3000 ,60.0000 ],[30.3100 ,60.0000 ],[30.3100 ,60.0100 ],[30.3000 ,60.0100 ],[30.3000 ,60.0000 ]]],
    },
    }],
    }
    landing ={
    "type":"FeatureCollection",
    "features":[{
    "type":"Feature",
    "geometry":{"type":"Point","coordinates":[30.3005 ,60.0005 ]},
    "properties":{"name":"base","is_primary":True },
    }],
    }
    uavs =json .dumps ([{
    "name":"low-quad",
    "uav_type":"multirotor",
    "speed_mps":12 ,
    "max_flight_time_s":2400 ,
    "max_altitude_m":100 ,
    "energy_wh":300 ,
    "power_w":450 ,
    }])
    camera =json .dumps ({
    "name":"test",
    "focal_length_mm":35 ,
    "sensor_width_mm":36 ,
    "sensor_height_mm":24 ,
    "image_width_px":9504 ,
    "image_height_px":6336 ,
    })
    mission =json .dumps ({
    "survey_kind":"rgb",
    "gsd_m":0.05 ,
    "wind_direction_deg":90 ,
    "wind_speed_mps":5 ,
    "mode":"min_time",
    })
    resp =client .post (
    "/plan",
    files ={
    "zone":("zone.geojson",json .dumps (zone ).encode (),"application/json"),
    "landing":("landing.geojson",json .dumps (landing ).encode (),"application/json"),
    },
    data ={"uavs":uavs ,"camera":camera ,"mission":mission ,"start_time":"2026-09-18T08:00:00"},
    )
    assert resp .status_code ==400 
    assert "Ни один БВС"in resp .text or "violations"in resp .text 

def test_plan_success ():
    """API должен успешно строить план для допустимой миссии."""
    zone ={
    "type":"FeatureCollection",
    "features":[{
    "type":"Feature",
    "geometry":{
    "type":"Polygon",
    "coordinates":[[[30.3000 ,60.0000 ],[30.3100 ,60.0000 ],[30.3100 ,60.0100 ],[30.3000 ,60.0100 ],[30.3000 ,60.0000 ]]],
    },
    }],
    }
    landing ={
    "type":"FeatureCollection",
    "features":[{
    "type":"Feature",
    "geometry":{"type":"Point","coordinates":[30.3005 ,60.0005 ]},
    "properties":{"name":"base","is_primary":True },
    }],
    }
    uavs =json .dumps ([{
    "name":"quad",
    "uav_type":"multirotor",
    "speed_mps":12 ,
    "max_flight_time_s":2400 ,
    "max_altitude_m":1200 ,
    "energy_wh":300 ,
    "power_w":450 ,
    }])
    camera =json .dumps ({
    "name":"test",
    "focal_length_mm":35 ,
    "sensor_width_mm":36 ,
    "sensor_height_mm":24 ,
    "image_width_px":9504 ,
    "image_height_px":6336 ,
    })
    mission =json .dumps ({
    "survey_kind":"rgb",
    "gsd_m":0.10 ,
    "wind_direction_deg":90 ,
    "wind_speed_mps":5 ,
    "mode":"min_time",
    })
    resp =client .post (
    "/plan",
    files ={
    "zone":("zone.geojson",json .dumps (zone ).encode (),"application/json"),
    "landing":("landing.geojson",json .dumps (landing ).encode (),"application/json"),
    },
    data ={"uavs":uavs ,"camera":camera ,"mission":mission ,"start_time":"2026-09-18T08:00:00"},
    )
    assert resp .status_code ==200 
    data =resp .json ()
    assert "analytics"in data 
    assert "flights"in data 
    assert len (data ["flights"])>=1 
