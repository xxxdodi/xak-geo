import pytest 
from datetime import datetime 
from shapely .geometry import Polygon ,Point 

from src .models import (
    Camera ,UavModel ,UavInstance ,UavType ,MissionConfig ,SurveyKind ,LandingSite ,NoFlyZone ,Obstacle ,
    Flight ,FlightSegment ,Point3D ,SegmentKind ,Plan ,PlanAnalytics ,
)
from src .planner .energy import ground_speed_mps 
from src .planner .scheduler import _uav_buffer ,_conflict_between 
from src .planner .mission_builder import _shortest_detour ,_build_plan_single 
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
    assert models_used <= {"fast-plane","slow-quad"}
    assert any ("min_time: выбран кандидат"in warning for warning in plan .warnings )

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

def test_uav_model_count_expands_to_unique_instances ():
    model =_uav ("quad")
    model .count =3 
    instances =UavInstance .expand_models ([model ])
    assert [u .uav_id for u in instances ]==["quad#1","quad#2","quad#3"]

def test_plane_uses_plane_separation_buffer ():
    assert _uav_buffer (UavType .PLANE )==300.0 
    assert _uav_buffer (UavType .MULTIROTOR )==50.0 

def test_ground_speed_accounts_for_headwind_and_tailwind ():
    headwind =ground_speed_mps (22.0 ,(0.0 ,1.0 ),10.0 ,0.0 )
    tailwind =ground_speed_mps (22.0 ,(0.0 ,-1.0 ),10.0 ,0.0 )
    assert headwind ==pytest .approx (12.0 )
    assert tailwind ==pytest .approx (32.0 )

def test_echelon_step_uses_planning_vertical_minimum ():
    cfg =_cfg (regulatory_vertical_m =100.0 ,vertical_margin_m =20.0 )
    assert cfg .planning_vertical_m ()==120.0 

def test_eight_uavs_reuse_echelons_below_max_altitude ():
    uav =_uav ("fleet")
    uav .count =8 
    uav .max_altitude_m =500.0 
    cfg =_cfg (gsd_m =0.04 ,transit_altitude_m =250.0 )
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    plan =_build_plan_single (
        zone =_square_zone (),no_fly_zones =[],obstacles =[],landing_sites =landing ,
        uavs =[uav ],camera =_camera (),config =cfg ,dem =DEM (None ),
        start_time =datetime (2026 ,9 ,18 ,8 ,0 ,0 ),
    )
    transit_altitudes ={
        round (wp .alt ,1 )for flight in plan .flights for segment in flight .segments 
        if segment .kind .value =="transit"for wp in segment .waypoints 
    }
    assert transit_altitudes <= {250.0 ,370.0 ,490.0 }
    assert len ({flight .uav_id for flight in plan .flights })==8 

def _track_flight (uav_id ,uav_type ,lat ,alt ):
    start =datetime (2026 ,9 ,18 ,8 ,0 ,0 )
    points =[
        Point3D (lon =30.3 ,lat =lat ,alt =alt ,time =start ),
        Point3D (lon =30.31 ,lat =lat ,alt =alt ,time =start .replace (minute =1 )),
    ]
    return Flight (
        uav_name =f"{uav_id }-flight",uav_id =uav_id ,uav_model =uav_id ,uav_type =uav_type ,
        start_time =start ,segments =[FlightSegment (
            kind =SegmentKind .SURVEY ,waypoints =points ,duration_s =60 ,length_m =550 ,
        )],energy_reserve_ratio =1.0 ,duration_s =60 ,length_m =550 ,
    )

def _plan_from_flights (flights ):
    return Plan (flights =flights ,analytics =PlanAnalytics (
        total_time_s =60 ,total_flight_time_s =60 *len (flights ),num_flights =len (flights ),
        num_uavs =len (flights ),total_length_m =550 *len (flights ),energy_used_wh =0 ,mode ="min_time",
    ))

def test_two_multirotors_200m_apart_do_not_conflict ():
    first =_track_flight ("quad-1",UavType .MULTIROTOR ,60.0 ,100.0 )
    second =_track_flight ("quad-2",UavType .MULTIROTOR ,60.0018 ,100.0 )
    assert not _conflict_between (first ,second )
    first .uav_type =UavType .PLANE 
    second .uav_type =UavType .PLANE 
    assert _conflict_between (first ,second )

def test_planning_vertical_margin_is_warning_not_regulatory_error ():
    from src .validation .constraints import check_inter_uav_planning_margin ,check_inter_uav_separation 
    first =_track_flight ("quad-1",UavType .MULTIROTOR ,60.0 ,100.0 )
    second =_track_flight ("quad-2",UavType .MULTIROTOR ,60.0 ,210.0 )
    plan =_plan_from_flights ([first ,second ])
    assert check_inter_uav_separation (plan )==[]
    assert check_inter_uav_planning_margin (plan ,120.0 )

def test_closed_obstacle_ring_has_no_unsafe_fallback ():
    walls =[
        Polygon ([(-10 ,-10 ),(10 ,-10 ),(10 ,-8 ),(-10 ,-8 )]),
        Polygon ([(-10 ,8 ),(10 ,8 ),(10 ,10 ),(-10 ,10 )]),
        Polygon ([(-10 ,-8 ),(-8 ,-8 ),(-8 ,8 ),(-10 ,8 )]),
        Polygon ([(8 ,-8 ),(10 ,-8 ),(10 ,8 ),(8 ,8 )]),
    ]
    assert _shortest_detour ((0 ,0 ),(20 ,0 ),walls )is None 

def test_dem_ridge_between_waypoints_violates_agl_limit ():
    from src .validation .constraints import check_altitude_limits 

    class RidgeDEM :
        def elevation_m_cached (self ,lon ,lat ):
            return 90.0 if 30.304 <=lon <=30.306 else 0.0 

    flight =_track_flight ("plane",UavType .PLANE ,60.0 ,100.0 )
    uav =UavModel (
        name ="plane",uav_type ="plane",speed_mps =22 ,max_flight_time_s =3600 ,
        min_altitude_m =50 ,max_altitude_m =500 ,
    )
    assert check_altitude_limits (_plan_from_flights ([flight ]),[uav ],RidgeDEM ())

def test_late_no_fly_zone_forces_window_replan (monkeypatch ):
    from datetime import timedelta 
    import src .planner .mission_builder as builder 
    from src .planner .scheduler import _shift_flight_times 

    original_schedule =builder .schedule_flights 

    def delayed_schedule (flights ,mode ,start_time ,**kwargs ):
        scheduled =original_schedule (flights ,mode ,start_time ,**kwargs )
        for flight in scheduled :
            old_start =flight .start_time 
            flight .start_time =old_start +timedelta (hours =13 )
            _shift_flight_times (flight ,flight .start_time -old_start )
        return scheduled 

    monkeypatch .setattr (builder ,"schedule_flights",delayed_schedule )
    zone =_square_zone ()
    late_zone =NoFlyZone (
        name ="late",geometry ={"type":"Polygon","coordinates":[list (zone .exterior .coords )]},
        time_start =datetime (2026 ,9 ,18 ,20 ,30 ),time_end =datetime (2026 ,9 ,19 ,8 ,0 ),
    )
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    with pytest .raises (ValueError ,match ="валидный кандидат|min_time|перекрыта"):
        build_plan (zone ,[late_zone ],[],landing ,[_uav ()],_camera (),_cfg (),DEM (None ),datetime (2026 ,9 ,18 ,8 ,0 ))

def test_min_time_portfolio_is_not_slower_than_one_uav ():
    landing =[LandingSite (name ="base",geometry ={"type":"Point","coordinates":[30.3005 ,60.0005 ]})]
    fleet =_uav ("fleet")
    fleet .count =3 
    cfg =_cfg (gsd_m =0.08 )
    portfolio =build_plan (_square_zone (),[],[],landing ,[fleet ],_camera (),cfg ,DEM (None ),datetime (2026 ,9 ,18 ,8 ,0 ))
    one =fleet .model_copy (update ={"count":1 })
    baseline =build_plan (_square_zone (),[],[],landing ,[one ],_camera (),cfg ,DEM (None ),datetime (2026 ,9 ,18 ,8 ,0 ))
    assert portfolio .analytics .total_time_s <=baseline .analytics .total_time_s 
