from datetime import datetime

from shapely.geometry import Polygon

from src.io.dem import DEM
from src.models import Camera, LandingSite, MissionConfig, NoFlyZone, UavModel
from src.planner.mission_builder import build_plan
from src.validation.constraints import validate_plan

START = datetime(2026, 9, 18, 8, 0, 0)
CAMERA = Camera(
    name="Sony A7R IV",
    focal_length_mm=35,
    sensor_width_mm=36,
    sensor_height_mm=24,
    image_width_px=9504,
    image_height_px=6336,
)
LANDING = [LandingSite(name="base", geometry={"type": "Point", "coordinates": [30.3005, 60.0005]})]
FLEET = [
    UavModel(
        name="geoscan-201",
        count=3,
        uav_type="plane",
        speed_mps=22,
        max_flight_time_s=7200,
        turn_radius_m=150,
        min_altitude_m=50,
        max_altitude_m=500,
        max_wind_mps=12,
        energy_wh=500,
        power_w=250,
    )
]


def scenarios():
    simple = Polygon([(30.3000, 60.0000), (30.3300, 60.0000), (30.3300, 60.0200), (30.3000, 60.0200)])
    with_hole = Polygon(
        [(30.3000, 60.0000), (30.3400, 60.0000), (30.3400, 60.0250), (30.3000, 60.0250)],
        holes=[[(30.3140, 60.0080), (30.3220, 60.0080), (30.3220, 60.0160), (30.3140, 60.0160)]],
    )
    large = Polygon([(30.3000, 60.0000), (30.5000, 60.0000), (30.5000, 60.1000), (30.3000, 60.1000)])
    timed_zone = NoFlyZone(
        name="timed",
        geometry={
            "type": "Polygon",
            "coordinates": [[[30.326, 60.006], [30.332, 60.006], [30.332, 60.018], [30.326, 60.018], [30.326, 60.006]]],
        },
        time_start=datetime(2026, 9, 18, 7, 30),
        time_end=datetime(2026, 9, 18, 12, 0),
    )
    return [
        ("simple", simple, [], 3.0),
        ("hole_and_timed_nfz", with_hole, [timed_zone], 5.0),
        ("strong_wind", simple, [], 10.0),
        ("many_uavs", simple, [], 8.0),
        ("large_multi_sortie", large, [], 5.0),
    ]


def run_strategy(zone, no_fly, wind, mode, fleet):
    config = MissionConfig(
        survey_kind="rgb",
        gsd_m=0.04,
        overlap_along=0.7,
        overlap_across=0.5,
        wind_direction_deg=90,
        wind_speed_mps=wind,
        transit_altitude_m=250,
        mode=mode,
    )
    plan = build_plan(zone, no_fly, [], LANDING, fleet, CAMERA, config, DEM(None), START)
    ok, errors = validate_plan(plan, no_fly, [], LANDING, fleet, config.reserve_energy_ratio, DEM(None))
    return plan, ok, errors


def main():
    rows = []
    for name, zone, no_fly, wind in scenarios():
        scenario_fleet =[
            FLEET [0 ].model_copy (update ={"count":8 if name in {"many_uavs","large_multi_sortie"}else FLEET [0 ].count })
        ]
        strategies = [
            ("min_time", "min_time", scenario_fleet),
            ("min_flight_time", "min_flight_time", scenario_fleet),
            ("one_best_uav", "min_time", [FLEET[0].model_copy(update={"count": 1})]),
        ]
        for strategy, mode, fleet in strategies:
            try:
                plan, ok, errors = run_strategy(zone, no_fly, wind, mode, fleet)
                rows.append(
                    (
                        name,
                        strategy,
                        round(plan.analytics.total_time_s / 60, 1),
                        round(plan.analytics.total_flight_time_s / 60, 1),
                        plan.analytics.num_flights,
                        plan.analytics.num_uavs,
                        plan.analytics.coverage_pct,
                        "ok" if ok else f"failed ({len(errors)})",
                    )
                )
            except ValueError as exc:
                rows.append((name, strategy, "-", "-", "-", "-", "-", f"rejected: {exc}"))
    print("| Scenario | Strategy | Project min | Flight min | Flights | UAVs | Coverage % | Validation |")
    print("|---|---|---:|---:|---:|---:|---:|---|")
    for row in rows:
        print("| " + " | ".join(map(str, row)) + " |")


if __name__ == "__main__":
    main()
