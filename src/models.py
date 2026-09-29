from __future__ import annotations 

from datetime import datetime ,timedelta 
from enum import Enum 
from typing import List ,Optional ,Tuple 

from pydantic import BaseModel ,Field ,field_validator 

class UavType (str ,Enum ):
    PLANE ="plane"
    MULTIROTOR ="multirotor"

class Camera (BaseModel ):
    name :str 
    focal_length_mm :float =Field (...,gt =0 ,description ="Фокусное расстояние, мм")
    sensor_width_mm :float =Field (...,gt =0 ,description ="Ширина матрицы, мм")
    sensor_height_mm :float =Field (...,gt =0 ,description ="Высота матрицы, мм")
    image_width_px :int =Field (...,gt =0 ,description ="Разрешение по горизонтали, пикс")
    image_height_px :int =Field (...,gt =0 ,description ="Разрешение по вертикали, пикс")
    pixel_size_mm :Optional [float ]=None 

    def model_post_init (self ,__context ):
        if self .pixel_size_mm is None :
            self .pixel_size_mm =self .sensor_width_mm /self .image_width_px 

    def gsd_to_altitude (self ,gsd_m :float )->float :
        """Высота AGL по целевому GSD (м/пикс)."""
        return gsd_m *self .focal_length_mm /self .pixel_size_mm 

    def footprint_width (self ,altitude_m :float )->float :
        """Ширина полосы съёмки на земле, м."""
        return altitude_m *self .sensor_width_mm /self .focal_length_mm 

    def footprint_height (self ,altitude_m :float )->float :
        """Высота кадра на земле, м."""
        return altitude_m *self .sensor_height_mm /self .focal_length_mm 

    def photo_interval_m (self ,altitude_m :float ,overlap_along :float )->float :
        """Расстояние между точками съёмки (центрами кадров) по трассе, м."""
        return self .footprint_height (altitude_m )*(1.0 -overlap_along )

class UavModel (BaseModel ):
    name :str 
    uav_type :UavType 
    count :int =Field (1 ,ge =1 ,description ="Количество одинаковых бортов во входной конфигурации")
    speed_mps :float =Field (...,gt =0 ,description ="Воздушная крейсерская скорость, м/с")
    max_flight_time_s :float =Field (...,gt =0 ,description ="Максимальное время полёта, с")
    turn_radius_m :float =Field (0.0 ,ge =0 ,description ="Радиус разворота, м (0 для коптера)")
    min_altitude_m :float =Field (30.0 ,ge =0 ,description ="Минимальная высота AGL, м")
    max_altitude_m :float =Field (500.0 ,gt =0 ,description ="Максимальная высота AGL, м")
    max_wind_mps :float =Field (15.0 ,gt =0 ,description ="Предельный ветер, м/с")
    energy_wh :float =Field (0.0 ,ge =0 ,description ="Энергия батареи, Вт·ч (необязательно)")
    power_w :float =Field (0.0 ,ge =0 ,description ="Средняя потребляемая мощность, Вт")

    def hover (self )->bool :
        return self .uav_type ==UavType .MULTIROTOR 

    def safety_buffer_m (self )->float :
        return 50.0 if self .hover ()else 300.0 

    def max_range_m (self )->float :
        return self .speed_mps *self .max_flight_time_s 

    def energy_consumption_wh (self ,time_s :float )->float :
        return self .power_w *(time_s /3600.0 )

    def is_feasible_wind (self ,wind_speed_mps :float )->bool :
        return wind_speed_mps <=self .max_wind_mps 

    def is_feasible_altitude (self ,altitude_m :float )->bool :
        return self .min_altitude_m <=altitude_m <=self .max_altitude_m 

class UavInstance (BaseModel ):
    uav_id :str 
    model :UavModel 
    landing_site :Optional [str ]=None 

    @classmethod 
    def expand_models (cls ,models :List [UavModel ])->List ["UavInstance"]:
        instances =[]
        for model in models :
            for index in range (model .count ):
                suffix =f"#{index +1 }"if model .count >1 else ""
                instances .append (cls (uav_id =f"{model .name }{suffix }",model =model ))
        return instances 

class NoFlyZone (BaseModel ):
    name :str =""
    geometry :dict 
    altitude_min_m :Optional [float ]=None 
    altitude_max_m :Optional [float ]=None 
    time_start :Optional [datetime ]=None 
    time_end :Optional [datetime ]=None 

class Obstacle (BaseModel ):
    name :str =""
    geometry :dict 
    height_m :float 
    buffer_m :float =30.0 

class LandingSite (BaseModel ):
    name :str 
    geometry :dict 
    is_primary :bool =True 

class SurveyKind (str ,Enum ):
    RGB ="rgb"
    MULTISPECTRAL ="multispectral"
    IR ="ir"
    LIDAR ="lidar"

SURVEY_OVERLAP ={
SurveyKind .RGB :0.5 ,
SurveyKind .MULTISPECTRAL :0.6 ,
SurveyKind .IR :0.6 ,
SurveyKind .LIDAR :0.3 ,
}

class MissionConfig (BaseModel ):
    survey_kind :SurveyKind =SurveyKind .RGB 
    gsd_m :float =Field (...,gt =0 ,description ="Целевое пространственное разрешение, м/пикс")
    overlap_along :float =Field (0.7 ,ge =0 ,lt =1 ,description ="Продольное перекрытие")
    overlap_across :Optional [float ]=None 
    wind_direction_deg :float =Field (0.0 ,ge =0 ,lt =360 ,description ="Направление ветра, град")
    wind_speed_mps :float =Field (0.0 ,ge =0 ,description ="Скорость ветра, м/с")
    transit_altitude_m :Optional [float ]=Field (None ,ge =0 ,description ="Базовая высота транзита AGL, м")
    regulatory_vertical_m :float =Field (100.0 ,gt =0 )
    vertical_margin_m :float =Field (20.0 ,ge =0 )
    reserve_energy_ratio :float =Field (0.2 ,ge =0 ,lt =1 )

    def planning_vertical_m (self )->float :
        return self .regulatory_vertical_m +self .vertical_margin_m 
    turnaround_buffer_m :float =100.0 
    mode :str =Field ("min_time",pattern ="^(min_time|min_flight_time)$")

    def effective_across_overlap (self )->float :
        if self .overlap_across is not None :
            return self .overlap_across 
        return SURVEY_OVERLAP .get (self .survey_kind ,0.5 )

class Point3D (BaseModel ):
    lon :float 
    lat :float 
    alt :float =0.0 
    time :Optional [datetime ]=None 

class SegmentKind (str ,Enum ):
    TAKEOFF ="takeoff"
    TRANSIT ="transit"
    SURVEY ="survey"
    TURN ="turn"
    RETURN ="return"
    LANDING ="landing"

class FlightSegment (BaseModel ):
    kind :SegmentKind 
    waypoints :List [Point3D ]
    duration_s :float 
    length_m :float 
    turn_radius_m :float =0.0 

class Flight (BaseModel ):
    uav_name :str 
    uav_id :str 
    uav_model :str 
    uav_type :UavType 
    start_time :datetime 
    segments :List [FlightSegment ]
    landing_site :Optional [str ]=None 
    energy_used_wh :float =0.0 
    energy_reserve_ratio :float =0.0 
    duration_s :float =0.0 
    length_m :float =0.0 
    is_valid :bool =True 
    warnings :List [str ]=[]

class PlanAnalytics (BaseModel ):
    total_time_s :float 
    total_flight_time_s :float 
    num_flights :int 
    num_uavs :int 
    total_length_m :float 
    energy_used_wh :float 
    mode :str 
    coverage_pct :Optional [float ]=None 

class Plan (BaseModel ):
    flights :List [Flight ]
    analytics :PlanAnalytics 
    warnings :List [str ]=[]

class GeoBounds (BaseModel ):
    min_lon :float 
    min_lat :float 
    max_lon :float 
    max_lat :float 
