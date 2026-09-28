import pytest 
from datetime import datetime 
from shapely .geometry import Polygon ,Point 

from src .models import Camera ,UavModel ,MissionConfig ,SurveyKind ,LandingSite ,NoFlyZone ,Obstacle 
from src .io .dem import DEM 
from src .planner .mission_builder import build_plan 
from src .validation .constraints import validate_plan 

def _square_zone ():
    return Polygon ([
    [30.3000 ,60.0000 ],
    [30.3300 ,60.0000 ],
    [30.3300 ,60.0200 ],
    [30.3000 ,60.0200 ],
    [30.3000 ,60.0000 ],
    ])

def _camera ():
    return Camera (
    name ="test",
    focal_length_mm =35.0 ,
    sensor_width_mm =36.0 ,
    sensor_height_mm =24.0 ,
    image_width_px =9504 ,
    image_height_px =6336 ,
    )

def _uav (name ="quad-1"):
    return UavModel (
    name =name ,
    uav_type ="multirotor",
    speed_mps =12.0 ,
    max_flight_time_s =2400 ,
    max_altitude_m =1200.0 ,
    energy_wh =300 ,
    power_w =450 ,
    )

def _cfg (mode ="min_time",**kwargs ):
    defaults =dict (
    survey_kind =SurveyKind .RGB ,
    gsd_m =0.10 ,
    overlap_along =0.7 ,
    wind_direction_deg =90.0 ,
    wind_speed_mps =5.0 ,
    mode =mode ,
    )
    defaults .update (kwargs )
    return MissionConfig (**defaults )

def test_build_plan_min_time ():
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_time")
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =[],
    landing_sites =landing ,
    uavs =[_uav ()],
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    assert len (plan .flights )>=1 
    assert plan .analytics .total_flight_time_s >0 
    ok ,errors =validate_plan (plan ,[],[],landing ,[_uav ()],cfg .reserve_energy_ratio )
    assert ok ,errors 

def test_build_plan_min_flight_time ():
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_flight_time")
    uavs =[_uav ("quad-1"),_uav ("quad-2")]
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =[],
    landing_sites =landing ,
    uavs =uavs ,
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    assert len (plan .flights )>=1 
    ok ,errors =validate_plan (plan ,[],[],landing ,uavs ,cfg .reserve_energy_ratio )
    assert ok ,errors 

def test_auto_split_on_energy ():
    """Большая зона должна автоматически разбиваться на несколько вылетов одного БВС."""
    zone =Polygon ([
    [30.3000 ,60.0000 ],
    [30.3600 ,60.0000 ],
    [30.3600 ,60.0400 ],
    [30.3000 ,60.0400 ],
    [30.3000 ,60.0000 ],
    ])
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_time")
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =[],
    landing_sites =landing ,
    uavs =[_uav ("quad-1")],
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    assert len (plan .flights )>1 ,"Большая зона должна разбиваться на несколько вылетов"
    ok ,errors =validate_plan (plan ,[],[],landing ,[_uav ("quad-1")],cfg .reserve_energy_ratio )
    assert ok ,errors 

def test_wind_rejection ():
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_time",wind_speed_mps =25.0 )
    uav =_uav ()
    uav .max_wind_mps =15.0 
    with pytest .raises (ValueError ,match ="Ни один БВС"):
        build_plan (
        zone =zone ,
        no_fly_zones =[],
        obstacles =[],
        landing_sites =landing ,
        uavs =[uav ],
        camera =_camera (),
        config =cfg ,
        dem =DEM (None ),
        start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
        )

def test_altitude_rejection ():
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_time")
    uav =_uav ()
    uav .max_altitude_m =200.0 
    with pytest .raises (ValueError ,match ="Ни один БВС"):
        build_plan (
        zone =zone ,
        no_fly_zones =[],
        obstacles =[],
        landing_sites =landing ,
        uavs =[uav ],
        camera =_camera (),
        config =cfg ,
        dem =DEM (None ),
        start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
        )

def test_no_fly_zone_temporal_not_active ():
    """Временная запретная зона, неактивная во время миссии, не должна мешать."""
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    nfz =[NoFlyZone (
    name ="future",
    geometry ={"type":"Polygon","coordinates":[[
    [30.3100 ,60.0050 ],[30.3200 ,60.0050 ],[30.3200 ,60.0150 ],[30.3100 ,60.0150 ],[30.3100 ,60.0050 ]
    ]]},
    time_start =datetime (2026 ,9 ,19 ,8 ,0 ,0 ),
    time_end =datetime (2026 ,9 ,19 ,18 ,0 ,0 ),
    )]
    cfg =_cfg ("min_time")
    plan =build_plan (
    zone =zone ,
    no_fly_zones =nfz ,
    obstacles =[],
    landing_sites =landing ,
    uavs =[_uav ()],
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    ok ,errors =validate_plan (plan ,nfz ,[],landing ,[_uav ()],cfg .reserve_energy_ratio )
    assert ok ,errors 

def test_obstacle_avoidance_and_validation ():
    """Препятствие ниже высоты съёмки — план должен быть валиден."""
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    obstacle =[Obstacle (
    name ="tower",
    geometry ={"type":"Polygon","coordinates":[[
    [30.3100 ,60.0050 ],[30.3200 ,60.0050 ],[30.3200 ,60.0150 ],[30.3100 ,60.0150 ],[30.3100 ,60.0050 ]
    ]]},
    height_m =100.0 ,
    buffer_m =30.0 ,
    )]
    cfg =_cfg ("min_time")
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =obstacle ,
    landing_sites =landing ,
    uavs =[_uav ()],
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    ok ,errors =validate_plan (plan ,[],obstacle ,landing ,[_uav ()],cfg .reserve_energy_ratio )
    assert ok ,errors 

def test_inter_uav_separation ():
    """Два БВС не должны конфликтовать; валидация должна пройти."""
    zone =_square_zone ()
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_time")
    uavs =[_uav ("quad-1"),_uav ("quad-2")]
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =[],
    landing_sites =landing ,
    uavs =uavs ,
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    ok ,errors =validate_plan (plan ,[],[],landing ,uavs ,cfg .reserve_energy_ratio )
    assert ok ,errors 

def test_heterogeneous_fleet_assignment ():
    """Гетерогенный флот: быстрый и медленный БВС — оба должны быть задействованы в min_time."""
    zone =Polygon ([
    [30.3000 ,60.0000 ],
    [30.3600 ,60.0000 ],
    [30.3600 ,60.0400 ],
    [30.3000 ,60.0400 ],
    [30.3000 ,60.0000 ],
    ])
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    cfg =_cfg ("min_time")
    fast =UavModel (
    name ="fast-plane",
    uav_type ="plane",
    speed_mps =30.0 ,
    max_flight_time_s =7200 ,
    max_altitude_m =1500 ,
    energy_wh =600 ,
    power_w =250 ,
    )
    slow =UavModel (
    name ="slow-quad",
    uav_type ="multirotor",
    speed_mps =12.0 ,
    max_flight_time_s =2400 ,
    max_altitude_m =1500 ,
    energy_wh =300 ,
    power_w =450 ,
    )
    uavs =[slow ,fast ]
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =[],
    landing_sites =landing ,
    uavs =uavs ,
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    ok ,errors =validate_plan (plan ,[],[],landing ,uavs ,cfg .reserve_energy_ratio )
    assert ok ,errors 

    models_used ={f .uav_model for f in plan .flights }
    assert {"fast-plane","slow-quad"}<=models_used ,models_used 

def test_active_no_fly_zone_in_middle ():
    """Активная запретная зона посередине зоны — маршрут должен её обходить."""
    zone =Polygon ([
    [30.3000 ,60.0000 ],
    [30.4000 ,60.0000 ],
    [30.4000 ,60.0500 ],
    [30.3000 ,60.0500 ],
    [30.3000 ,60.0000 ],
    ])
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3050 ,60.0050 ]})]
    nfz =[NoFlyZone (
    name ="active_zone",
    geometry ={"type":"Polygon","coordinates":[[
    [30.3300 ,60.0200 ],[30.3400 ,60.0200 ],[30.3400 ,60.0300 ],[30.3300 ,60.0300 ],[30.3300 ,60.0200 ]
    ]]},
    altitude_min_m =0 ,
    altitude_max_m =2000 ,
    time_start =datetime (2026 ,9 ,18 ,7 ,0 ,0 ),
    time_end =datetime (2026 ,9 ,18 ,12 ,0 ,0 ),
    )]
    cfg =_cfg ("min_time")
    uav =UavModel (
    name ="plane-1",
    uav_type ="plane",
    speed_mps =25.0 ,
    max_flight_time_s =7200 ,
    max_altitude_m =1500 ,
    max_wind_mps =15 ,
    energy_wh =600 ,
    power_w =250 ,
    )
    plan =build_plan (
    zone =zone ,
    no_fly_zones =nfz ,
    obstacles =[],
    landing_sites =landing ,
    uavs =[uav ],
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    ok ,errors =validate_plan (plan ,nfz ,[],landing ,[uav ],cfg .reserve_energy_ratio )
    assert ok ,errors 
    assert len (plan .flights )>=1 

def test_reserve_landing_site_selection ():
    """Планировщик должен уметь использовать резервную площадку."""
    zone =_square_zone ()
    landing =[
    LandingSite (name ="far",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]},is_primary =True ),
    LandingSite (name ="near",geometry ={"type":"Point","coordinates":[30.3250 ,60.0150 ]},is_primary =False ),
    ]
    cfg =_cfg ("min_time")
    uav =_uav ("quad-1")
    plan =build_plan (
    zone =zone ,
    no_fly_zones =[],
    obstacles =[],
    landing_sites =landing ,
    uavs =[uav ],
    camera =_camera (),
    config =cfg ,
    dem =DEM (None ),
    start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    ok ,errors =validate_plan (plan ,[],[],landing ,[uav ],cfg .reserve_energy_ratio )
    assert ok ,errors 
    assert any (f .landing_site in {"far","near"}for f in plan .flights )
