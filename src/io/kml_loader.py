from pathlib import Path 
from typing import Any ,Dict ,List ,Optional ,Tuple 

from lxml import etree 
from shapely .geometry import shape ,Polygon ,Point ,LineString 

KML_NS ="{http://www.opengis.net/kml/2.2}"

def _coord_text_to_points (text :str )->List [List [float ]]:
    points =[]
    for token in text .strip ().replace (","," ").split ():
        parts =token .split (",")
        if len (parts )>=2 :
            points .append ([
            float (parts [0 ]),
            float (parts [1 ]),
            float (parts [2 ])if len (parts )>2 and parts [2 ]else 0.0 ,
            ])
    return points 

def _extract_coordinates (elem )->Optional [List [List [float ]]]:
    coords =elem .find (f".//{KML_NS }coordinates")
    if coords is None or coords .text is None :
        return None 
    return _coord_text_to_points (coords .text )

def _extract_name (elem )->str :
    name =elem .find (f"{KML_NS }name")
    return name .text .strip ()if name is not None and name .text else ""

def _extract_extended_data (elem )->Dict [str ,Any ]:
    props :Dict [str ,Any ]={}
    ext =elem .find (f"{KML_NS }ExtendedData")
    if ext is None :
        return props 
    for data in ext .findall (f"{KML_NS }Data"):
        name =data .get ("name")
        value_elem =data .find (f"{KML_NS }value")
        if name and value_elem is not None and value_elem .text :
            props [name ]=value_elem .text .strip ()
    for schema_data in ext .findall (f".//{KML_NS }SimpleData"):
        name =schema_data .get ("name")
        if name and schema_data .text :
            props [name ]=schema_data .text .strip ()
    return props 

def _try_float (value :Any )->Optional [float ]:
    if value is None :
        return None 
    try :
        return float (value )
    except (ValueError ,TypeError ):
        return None 

def _try_datetime (value :Any )->Optional [str ]:
    if value is None :
        return None 
    try :
        from datetime import datetime 

        datetime .fromisoformat (str (value ).replace ("Z","+00:00"))
        return str (value )
    except Exception :
        return None 

def _polygon_from_coords (coords :List [List [float ]])->Optional [Polygon ]:
    if not coords :
        return None 
    lons_lats =[(c [0 ],c [1 ])for c in coords ]
    if len (lons_lats )<3 :
        return None 
    return Polygon (lons_lats )

def _polygon_from_kml_polygon (poly_elem )->Optional [Polygon ]:
    outer_elem =poly_elem .find (f"{KML_NS }outerBoundaryIs/{KML_NS }LinearRing/{KML_NS }coordinates")
    if outer_elem is None or outer_elem .text is None :
        return None 
    outer_coords =_coord_text_to_points (outer_elem .text )
    if len (outer_coords )<3 :
        return None 
    outer =[(c [0 ],c [1 ])for c in outer_coords ]

    holes =[]
    for inner in poly_elem .findall (f"{KML_NS }innerBoundaryIs/{KML_NS }LinearRing/{KML_NS }coordinates"):
        if inner .text :
            inner_coords =_coord_text_to_points (inner .text )
            if len (inner_coords )>=3 :
                holes .append ([(c [0 ],c [1 ])for c in inner_coords ])

    return Polygon (outer ,holes )

def load_polygon_from_kml (path :str )->Polygon :
    tree =etree .parse (path )
    root =tree .getroot ()
    for placemark in root .iter (f"{KML_NS }Placemark"):
        poly =placemark .find (f".//{KML_NS }Polygon")
        if poly is None :
            continue 
        polygon =_polygon_from_kml_polygon (poly )
        if polygon is not None :
            return polygon 
    raise ValueError (f"В {path } не найден Polygon")

def _placemark_properties (placemark )->Dict [str ,Any ]:
    props =_extract_extended_data (placemark )
    props ["name"]=_extract_name (placemark )

    aliases ={
    "altitude_min_m":["altitude_min_m","altMin","alt_min","minAltitude","min_altitude"],
    "altitude_max_m":["altitude_max_m","altMax","alt_max","maxAltitude","max_altitude"],
    "time_start":["time_start","timeStart","startTime","start_time","begin"],
    "time_end":["time_end","timeEnd","endTime","end_time","end"],
    "height_m":["height_m","height","h"],
    "buffer_m":["buffer_m","buffer","safety_buffer"],
    "is_primary":["is_primary","isPrimary","primary"],
    }
    normalized :Dict [str ,Any ]={}
    for key ,candidates in aliases .items ():
        for c in candidates :
            if c in props :
                normalized [key ]=props [c ]
                break 
    normalized .update ({k :v for k ,v in props .items ()if k not in normalized })
    return normalized 

def load_features_from_kml (path :str )->List [Dict [str ,Any ]]:
    tree =etree .parse (path )
    root =tree .getroot ()
    features =[]
    for placemark in root .iter (f"{KML_NS }Placemark"):
        props =_placemark_properties (placemark )
        geom =None 
        poly =placemark .find (f".//{KML_NS }Polygon")
        if poly is not None :
            polygon =_polygon_from_kml_polygon (poly )
            if polygon is not None :
                geom =shape (polygon ).__geo_interface__ 
        else :
            coords =_extract_coordinates (placemark )
            if coords :
                if placemark .find (f".//{KML_NS }Point")is not None :
                    geom ={"type":"Point","coordinates":coords [0 ]}
                elif placemark .find (f".//{KML_NS }LineString")is not None :
                    geom ={"type":"LineString","coordinates":coords }
        if geom :

            for k in ("altitude_min_m","altitude_max_m","height_m","buffer_m"):
                if k in props :
                    props [k ]=_try_float (props [k ])
            if "is_primary"in props :
                props ["is_primary"]=str (props ["is_primary"]).lower ()in ("true","1","yes","да")
            for k in ("time_start","time_end"):
                if k in props :
                    val =_try_datetime (props [k ])
                    props [k ]=val 
            features .append ({"properties":props ,"geometry":geom })
    return features 
