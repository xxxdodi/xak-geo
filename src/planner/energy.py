from math import cos ,radians ,sin ,sqrt 
from typing import Optional ,Tuple 

from src .models import UavModel 

def ground_speed_mps (
    airspeed_mps :float ,
    track_unit :Tuple [float ,float ],
    wind_speed_mps :float ,
    wind_from_deg :float ,
)->Optional [float ]:
    direction =radians (wind_from_deg )
    wind =(-wind_speed_mps *sin (direction ),-wind_speed_mps *cos (direction ))
    tx ,ty =track_unit 
    along =wind [0 ]*tx +wind [1 ]*ty 
    cross =wind [0 ]*(-ty )+wind [1 ]*tx 
    if abs (cross )>=airspeed_mps :
        return None 
    speed =sqrt (airspeed_mps **2 -cross **2 )+along 
    return speed if speed >0 else None 

def line_ground_speed_mps (uav :UavModel ,line ,wind_speed_mps :float ,wind_from_deg :float )->Optional [float ]:
    if line .is_empty or line .length <=0 :
        return uav .speed_mps 
    x0 ,y0 =line .coords [0 ]
    x1 ,y1 =line .coords [-1 ]
    length =((x1 -x0 )**2 +(y1 -y0 )**2 )**0.5 
    if length <=0 :
        return uav .speed_mps 
    return ground_speed_mps (uav .speed_mps ,((x1 -x0 )/length ,(y1 -y0 )/length ),wind_speed_mps ,wind_from_deg )

def available_flight_time (uav :UavModel ,reserve_ratio :float =0.2 )->float :
    """Доступное время полёта с учётом резервного запаса энергии, с.
    Ограничено и заявленным временем, и энергией батареи (energy_wh/power_w)."""
    t =uav .max_flight_time_s *(1.0 -reserve_ratio )
    if uav .energy_wh >0 and uav .power_w >0 :
        t =min (t ,uav .energy_wh /uav .power_w *3600.0 *(1.0 -reserve_ratio ))
    return t 

def available_flight_range (uav :UavModel ,reserve_ratio :float =0.2 )->float :
    return available_flight_time (uav ,reserve_ratio )*uav .speed_mps 

def flight_energy_model (uav :UavModel ,duration_s :float )->float :
    """Упрощённая линейная модель расхода энергии, Вт·ч.
    Если мощность не задана — пропорционально времени полёта от батареи."""
    if uav .power_w >0 :
        return uav .energy_consumption_wh (duration_s )
    if uav .energy_wh >0 and uav .max_flight_time_s >0 :
        ratio =duration_s /uav .max_flight_time_s 
        return uav .energy_wh *ratio 

    return 200.0 *(duration_s /3600.0 )

def reserve_ok (uav :UavModel ,planned_duration_s :float ,reserve_ratio :float )->bool :
    return planned_duration_s <=available_flight_time (uav ,reserve_ratio )
