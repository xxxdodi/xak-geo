from src .models import UavModel 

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
