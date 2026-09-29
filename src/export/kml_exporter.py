from datetime import datetime 
from typing import Any ,Dict ,List 

from lxml import etree 

from src .models import Plan ,Flight ,FlightSegment 

NS ="http://www.opengis.net/kml/2.2"

def _make_placemark (flight :Flight ,seg :FlightSegment ,idx :int )->etree .Element :
    placemark =etree .Element ("{%s}Placemark"%NS )
    name =etree .SubElement (placemark ,"{%s}name"%NS )
    name .text =f"{flight .uav_name } [{seg .kind .value }]"
    desc =etree .SubElement (placemark ,"{%s}description"%NS )
    desc .text =(
    f"uav: {flight .uav_name }\n"
    f"uav_id: {flight .uav_id }\n"
    f"model: {flight .uav_model }\n"
    f"type: {flight .uav_type .value }\n"
    f"segment: {idx }\n"
    f"kind: {seg .kind .value }\n"
    f"duration_s: {seg .duration_s :.1f}\n"
    f"length_m: {seg .length_m :.1f}\n"
    f"start_time: {flight .start_time .isoformat ()}"
    )
    line =etree .SubElement (placemark ,"{%s}LineString"%NS )
    coords =etree .SubElement (line ,"{%s}coordinates"%NS )
    txt =" ".join (f"{wp .lon :.8f},{wp .lat :.8f},{wp .alt :.1f}"for wp in seg .waypoints )
    coords .text =txt 
    return placemark 

def plan_to_kml (plan :Plan ,include_invalid :bool =True )->etree .Element :
    kml =etree .Element ("{%s}kml"%NS )
    doc =etree .SubElement (kml ,"{%s}Document"%NS )
    name =etree .SubElement (doc ,"{%s}name"%NS )
    name .text ="UAV mission plan"
    for flight in plan .flights :
        if not flight .is_valid and not include_invalid :
            continue 
        folder =etree .SubElement (doc ,"{%s}Folder"%NS )
        fname =etree .SubElement (folder ,"{%s}name"%NS )
        fname .text =flight .uav_name 
        for i ,seg in enumerate (flight .segments ):
            folder .append (_make_placemark (flight ,seg ,i ))
    return kml 
