let viewer = null;
let inputSources = {};

async function fetchToken() {
    try {
        const resp = await fetch('/config');
        if (!resp.ok) {
            console.warn('/config returned', resp.status);
            return '';
        }
        const cfg = await resp.json();
        return cfg.cesiumToken || '';
    } catch (err) {
        console.warn('Failed to load /config:', err);
        return '';
    }
}

async function initCesium() {
    const token = await fetchToken();
    if (token) {
        Cesium.Ion.defaultAccessToken = token;
    }

    const options = {
        animation: false,
        timeline: false,
        baseLayerPicker: false,
        geocoder: false,
        homeButton: false,
        sceneModePicker: false,
        navigationHelpButton: false,
        fullscreenButton: false,

        baseLayer: new Cesium.ImageryLayer(
            new Cesium.OpenStreetMapImageryProvider({
                url: 'https://tile.openstreetmap.org/',
                maximumLevel: 19,
                credit: '© OpenStreetMap contributors',
            })
        ),
    };

    if (token) {
        try {
            options.terrain = await Cesium.Terrain.fromWorldTerrain();
            console.log('Cesium World Terrain loaded');
        } catch (err) {
            console.warn('Failed to load Cesium World Terrain, using ellipsoid:', err);
            options.terrainProvider = new Cesium.EllipsoidTerrainProvider();
        }
    } else {
        options.terrainProvider = new Cesium.EllipsoidTerrainProvider();
        console.warn('Cesium ion token not set; using EllipsoidTerrainProvider + OSM.');
    }

    viewer = new Cesium.Viewer('cesiumContainer', options);
    setupCoordsOverlay();
}

function setupCoordsOverlay() {
    const container = document.getElementById('cesiumContainer');
    const coordsDiv = document.getElementById('coords');
    container.addEventListener('mousemove', (e) => {
        if (!viewer || !viewer.scene || !viewer.camera) return;
        const rect = container.getBoundingClientRect();
        const x = e.clientX - rect.left;
        const y = e.clientY - rect.top;
        if (x < 0 || y < 0 || x > rect.width || y > rect.height) return;
        const mouse = new Cesium.Cartesian2(x, y);
        const ray = viewer.camera.getPickRay(mouse);
        if (!ray) return;
        let cartesian = viewer.scene.globe.pick(ray, viewer.scene);
        if (!cartesian) {
            cartesian = viewer.camera.pickEllipsoid(mouse, viewer.scene.globe.ellipsoid);
        }
        if (cartesian) {
            const c = Cesium.Cartographic.fromCartesian(cartesian);
            const lon = Cesium.Math.toDegrees(c.longitude).toFixed(5);
            const lat = Cesium.Math.toDegrees(c.latitude).toFixed(5);
            const h = c.height.toFixed(1);
            coordsDiv.textContent = `Широта ${lat} | Долгота ${lon} | Высота ${h} м`;
        }
    });
}

async function loadExampleFile(inputId, url) {
    const input = document.getElementById(inputId);
    if (!input) return;
    try {
        const resp = await fetch(url);
        if (!resp.ok) {
            console.warn('Failed to load example', url, resp.status);
            return;
        }
        const blob = await resp.blob();
        const name = url.split('/').pop();
        const fileType = blob.type || 'application/octet-stream';
        const file = new File([blob], name, { type: fileType });
        const dt = new DataTransfer();
        dt.items.add(file);
        input.files = dt.files;
        console.log('Prepared file for', inputId, name);
        input.dispatchEvent(new Event('change', { bubbles: true }));
    } catch (err) {
        console.warn('Failed to load example file', url, err);
    }
}

const SCENARIOS = {
    basic: {
        files: {
            zoneFile: '/static/examples/basic/zone.geojson',
            noFlyFile: '/static/examples/basic/no_fly.geojson',
            obstacleFile: '/static/examples/basic/obstacles.geojson',
            landingFile: '/static/examples/basic/landing.geojson',
            demFile: '/static/examples/basic/dem.tif',
        },
        transitAlt: 250,
        gsd: 0.04,
        uavs: `[
  {"name":"quad-1","uav_type":"multirotor","speed_mps":12,"max_flight_time_s":2400,"energy_wh":300,"power_w":450}
]`,
    },
    mountain: {
        files: {
            zoneFile: '/static/examples/mountain/zone.geojson',
            noFlyFile: '/static/examples/mountain/no_fly.geojson',
            obstacleFile: '/static/examples/mountain/obstacles.geojson',
            landingFile: '/static/examples/mountain/landing.geojson',
            demFile: '/static/examples/mountain/dem.tif',
        },
        transitAlt: 600,
        gsd: 0.05,
        uavs: `[
  {"name":"m-quad-1","uav_type":"multirotor","speed_mps":10,"max_flight_time_s":2700,"energy_wh":320,"power_w":400},
  {"name":"m-quad-2","uav_type":"multirotor","speed_mps":10,"max_flight_time_s":2700,"energy_wh":320,"power_w":400},
  {"name":"m-quad-3","uav_type":"multirotor","speed_mps":10,"max_flight_time_s":2700,"energy_wh":320,"power_w":400},
  {"name":"m-plane-1","uav_type":"plane","speed_mps":20,"max_flight_time_s":7200,"energy_wh":500,"power_w":220}
]`,
    },
    fleet: {
        files: {
            zoneFile: '/static/examples/fleet/zone.geojson',
            noFlyFile: '/static/examples/fleet/no_fly.geojson',
            obstacleFile: '/static/examples/fleet/obstacles.geojson',
            landingFile: '/static/examples/fleet/landing.geojson',
            demFile: '/static/examples/fleet/dem.tif',
        },
        transitAlt: 350,
        gsd: 0.05,
        uavs: `[
  {"name":"q1","uav_type":"multirotor","speed_mps":12,"max_flight_time_s":3600,"energy_wh":500,"power_w":450},
  {"name":"q2","uav_type":"multirotor","speed_mps":12,"max_flight_time_s":3600,"energy_wh":500,"power_w":450},
  {"name":"q3","uav_type":"multirotor","speed_mps":12,"max_flight_time_s":3600,"energy_wh":500,"power_w":450},
  {"name":"q4","uav_type":"multirotor","speed_mps":12,"max_flight_time_s":3600,"energy_wh":500,"power_w":450},
  {"name":"p1","uav_type":"plane","speed_mps":25,"max_flight_time_s":7200,"energy_wh":600,"power_w":250},
  {"name":"p2","uav_type":"plane","speed_mps":25,"max_flight_time_s":7200,"energy_wh":600,"power_w":250},
  {"name":"p3","uav_type":"plane","speed_mps":25,"max_flight_time_s":7200,"energy_wh":600,"power_w":250},
  {"name":"p4","uav_type":"plane","speed_mps":25,"max_flight_time_s":7200,"energy_wh":600,"power_w":250}
]`,
    },
};

async function loadScenario(name) {
    const sc = SCENARIOS[name];
    if (!sc) return;
    for (const [inputId, url] of Object.entries(sc.files)) {
        if (!url) {
            const input = document.getElementById(inputId);
            if (input) input.value = '';
            continue;
        }
        await loadExampleFile(inputId, url);
    }
    document.getElementById('uavs').value = sc.uavs;
    document.getElementById('transitAlt').value = sc.transitAlt;
    if (sc.gsd != null) document.getElementById('gsd').value = sc.gsd;
}

initCesium()
    .then(() => loadScenario('basic'))
    .catch(console.error);

document.getElementById('scenarioButtons')?.addEventListener('click', async (e) => {
    if (!e.target.dataset.scenario) return;
    clearMap();
    await loadScenario(e.target.dataset.scenario);
});

function clearMap() {
    viewer.dataSources.removeAll();
    inputSources = {};
    document.getElementById('analytics').classList.add('hidden');
    ['zoneFile', 'noFlyFile', 'obstacleFile', 'landingFile', 'demFile'].forEach(id => {
        const el = document.getElementById(id);
        if (el) el.value = '';
    });
}

function readFile(file) {
    return new Promise((resolve, reject) => {
        const reader = new FileReader();
        reader.onload = e => resolve(e.target.result);
        reader.onerror = e => reject(e);
        reader.readAsText(file);
    });
}

async function loadFileOnMap(file, color, name) {
    if (!file) return;
    try {
        const text = await readFile(file);
        const isKml = file.name.toLowerCase().endsWith('.kml');
        let source;
        if (isKml) {
            source = await Cesium.KmlDataSource.load(text, { clampToGround: true });
        } else {
            const geojson = JSON.parse(text);
            source = await Cesium.GeoJsonDataSource.load(geojson, {
                stroke: color,
                fill: color.withAlpha(name === 'zone' ? 0.2 : 0.35),
                strokeWidth: 2,
                clampToGround: true,
            });
        }
        source.name = name;
        viewer.dataSources.add(source);
        console.log('Loaded', name, 'entities:', source.entities.values.length);
        if (name === 'zone') {
            try {
                viewer.zoomTo(source);
            } catch (zoomErr) {
                console.warn('zoomTo zone failed', zoomErr);
            }
        }
    } catch (err) {
        console.error('Failed to load', name, file.name, err);
        return;
    }
    const now = Cesium.JulianDate.now();
    console.log('Styling', name, 'entities:', source.entities.values.length);
    for (const entity of source.entities.values) {
        console.log(' entity', entity.id, 'polygon?', !!entity.polygon, 'point?', !!entity.point, 'pos?', !!entity.position);
        if (name === 'zone' && entity.polygon) {
            entity.polygon.outline = true;
            entity.polygon.outlineColor = Cesium.Color.GREEN;
            entity.polygon.outlineWidth = 2;
        } else if (name === 'noFly' && entity.polygon) {
            entity.polygon.material = Cesium.Color.RED.withAlpha(0.35);
            entity.polygon.outline = true;
            entity.polygon.outlineColor = Cesium.Color.RED;
            entity.polygon.outlineWidth = 2;
        } else if (name === 'obstacles' && entity.polygon) {
            entity.polygon.material = Cesium.Color.ORANGE.withAlpha(0.35);
            entity.polygon.outline = true;
            entity.polygon.outlineColor = Cesium.Color.ORANGE;
            entity.polygon.outlineWidth = 2;
        } else if (name === 'landing' && entity.position) {
            const siteName = entity.properties?.name?.getValue?.(now) || entity.name || 'База';
            console.log('  landing label', siteName);
            entity.point = {
                pixelSize: 12,
                color: Cesium.Color.DODGERBLUE,
                outlineColor: Cesium.Color.WHITE,
                outlineWidth: 2,
            };
            entity.label = {
                text: siteName,
                font: 'bold 14px sans-serif',
                fillColor: Cesium.Color.WHITE,
                outlineColor: Cesium.Color.BLACK,
                outlineWidth: 3,
                verticalOrigin: Cesium.VerticalOrigin.BOTTOM,
                horizontalOrigin: Cesium.HorizontalOrigin.CENTER,
                pixelOffset: new Cesium.Cartesian2(0, -16),
                show: true,
                showBackground: true,
                backgroundColor: Cesium.Color.BLACK.withAlpha(0.7),
                backgroundPadding: new Cesium.Cartesian2(6, 4),
            };
        }
    }
    inputSources[name] = source;
}

document.getElementById('zoneFile').addEventListener('change', e => {
    loadFileOnMap(e.target.files[0], Cesium.Color.GREEN, 'zone');
});
document.getElementById('noFlyFile').addEventListener('change', e => {
    loadFileOnMap(e.target.files[0], Cesium.Color.RED, 'noFly');
});
document.getElementById('obstacleFile').addEventListener('change', e => {
    loadFileOnMap(e.target.files[0], Cesium.Color.ORANGE, 'obstacles');
});
document.getElementById('landingFile').addEventListener('change', e => {
    loadFileOnMap(e.target.files[0], Cesium.Color.BLUE, 'landing');
});

document.getElementById('clearBtn').addEventListener('click', clearMap);
document.getElementById('tiltBtn').addEventListener('click', tiltCamera);
document.getElementById('topBtn').addEventListener('click', topDownCamera);

function tiltCamera() {
    if (!viewer) return;

    const position = Cesium.Cartesian3.clone(viewer.camera.position);
    viewer.camera.flyTo({
        destination: position,
        orientation: {
            heading: viewer.camera.heading,
            pitch: -0.15,
            roll: 0,
        },
        duration: 0.8,
    });
}

function topDownCamera() {
    if (!viewer) return;

    const position = Cesium.Cartesian3.clone(viewer.camera.position);
    viewer.camera.flyTo({
        destination: position,
        orientation: {
            heading: viewer.camera.heading,
            pitch: -Cesium.Math.PI / 2,
            roll: 0,
        },
        duration: 0.8,
    });
}

function colorForKind(kind) {
    switch (kind) {
        case 'takeoff': return Cesium.Color.LIME;
        case 'transit': return Cesium.Color.YELLOW;
        case 'survey': return Cesium.Color.CYAN;
        case 'return': return Cesium.Color.MAGENTA;
        case 'landing': return Cesium.Color.RED;
        default: return Cesium.Color.WHITE;
    }
}

const UAV_PALETTE = [
    '#00e5ff', '#ffea00', '#e040fb', '#40c4ff', '#f48fb1',
    '#7c4dff', '#ffffff', '#64ffda', '#304ffe', '#ff9e80',
    '#b388ff', '#80d8ff', '#ffd740', '#ea80fc', '#8c9eff', '#ccff90',
];
const uavColorMap = new Map();

function colorForUav(uav) {
    if (!uavColorMap.has(uav)) {
        const c = UAV_PALETTE[uavColorMap.size % UAV_PALETTE.length];
        uavColorMap.set(uav, Cesium.Color.fromCssColorString(c));
    }
    return uavColorMap.get(uav);
}

function uavCssColor(uav) {
    return uavColorMap.get(uav)?.toCssColorString() || '#ffffff';
}

function updateUavLegend() {
    const el = document.getElementById('uavLegend');
    if (!el) return;
    if (!uavColorMap.size) {
        el.innerHTML = '';
        return;
    }
    let html = '<h3>БВС</h3>';
    for (const [name] of uavColorMap) {
        html += `<div><span class="legend-color" style="background:${uavCssColor(name)}"></span> ${name}</div>`;
    }
    el.innerHTML = html;
}

function displayPlan(geojson) {

    const prev = viewer.dataSources.getByName('plan');
    if (prev.length) viewer.dataSources.remove(prev[0], true);

    uavColorMap.clear();
    const ds = new Cesium.CustomDataSource('plan');
    for (const feature of geojson.features) {
        if (!feature.geometry) continue;
        const geomType = feature.geometry.type;
        const kind = feature.properties?.segment_kind || 'route';
        const uav = feature.properties?.uav || '';
        const coords = feature.geometry.coordinates || [];
        const uavColor = uav ? colorForUav(uav) : colorForKind(kind);

        if (geomType === 'LineString' && coords.length >= 2) {
            const positions = coords
                .filter(c => Array.isArray(c) && c.length >= 2 && Number.isFinite(c[0]) && Number.isFinite(c[1]))
                .map(c => Cesium.Cartesian3.fromDegrees(c[0], c[1], c[2] || 0));
            if (positions.length < 2) continue;

            let material;
            let width = 2;
            if (kind === 'survey') {
                material = uavColor;
                width = 3;
            } else if (kind === 'return') {
                material = new Cesium.PolylineOutlineMaterialProperty({
                    color: uavColor.withAlpha(0.6),
                    outlineColor: Cesium.Color.BLACK.withAlpha(0.6),
                    outlineWidth: 1,
                });
            } else {
                material = new Cesium.PolylineDashMaterialProperty({ color: uavColor.withAlpha(0.85) });
            }
            ds.entities.add({
                polyline: {
                    positions: positions,
                    width: width,
                    material: material,
                    clampToGround: false,
                },
                name: `${uav} — ${kind}`,
            });
        } else if (geomType === 'Point' && coords.length >= 2) {
            const c = coords;
            const entity = {
                position: Cesium.Cartesian3.fromDegrees(c[0], c[1], c[2] || 0),
                point: { pixelSize: kind === 'turn' ? 6 : 10, color: uavColor, outlineColor: Cesium.Color.WHITE, outlineWidth: 2 },
                label: {
                    text: uav ? `${uav} — ${labelForKind(kind)}` : labelForKind(kind),
                    font: 'bold 13px sans-serif',
                    fillColor: Cesium.Color.WHITE,
                    outlineColor: Cesium.Color.BLACK,
                    outlineWidth: 3,
                    verticalOrigin: Cesium.VerticalOrigin.BOTTOM,
                    pixelOffset: new Cesium.Cartesian2(0, -14),
                    show: true,
                    showBackground: true,
                    backgroundColor: Cesium.Color.BLACK.withAlpha(0.7),
                    backgroundPadding: new Cesium.Cartesian2(6, 4),
                },
                name: `${uav} — ${kind}`,
            };

            const turnR = feature.properties?.turn_radius_m;
            if (kind === 'turn' && turnR > 0) {
                entity.ellipse = {
                    semiMajorAxis: turnR,
                    semiMinorAxis: turnR,
                    height: c[2] || 0,
                    material: uavColor.withAlpha(0.15),
                    outline: true,
                    outlineColor: uavColor.withAlpha(0.6),
                };
            }
            ds.entities.add(entity);
        }
    }
    viewer.dataSources.add(ds);
    viewer.zoomTo(ds);
    updateUavLegend();
}

function labelForKind(kind) {
    switch (kind) {
        case 'takeoff': return 'ВЗЛЁТ';
        case 'transit': return 'перелёт';
        case 'survey': return 'съёмка';
        case 'return': return 'возврат';
        case 'turn': return 'разворот';
        case 'landing': return 'ПОСАДКА';
        default: return kind;
    }
}

document.getElementById('planBtn').addEventListener('click', async () => {
    const loader = document.getElementById('loader');
    loader.classList.remove('hidden');

    try {
        const zoneFile = document.getElementById('zoneFile').files[0];
        const landingFile = document.getElementById('landingFile').files[0];
        if (!zoneFile || !landingFile) {
            alert('Выберите файлы зоны съёмки и точек взлёта/посадки');
            return;
        }

        const form = new FormData();
        form.append('zone', zoneFile);
        form.append('landing', landingFile);
        if (document.getElementById('noFlyFile').files[0]) {
            form.append('no_fly', document.getElementById('noFlyFile').files[0]);
        }
        if (document.getElementById('obstacleFile').files[0]) {
            form.append('obstacles', document.getElementById('obstacleFile').files[0]);
        }
        if (document.getElementById('demFile').files[0]) {
            form.append('dem', document.getElementById('demFile').files[0]);
        }

        const mission = {
            survey_kind: document.getElementById('surveyKind').value,
            gsd_m: parseFloat(document.getElementById('gsd').value),
            overlap_along: parseFloat(document.getElementById('overlapAlong').value),
            wind_direction_deg: parseFloat(document.getElementById('windDir').value),
            wind_speed_mps: parseFloat(document.getElementById('windSpeed').value),
            transit_altitude_m: parseFloat(document.getElementById('transitAlt').value),
            reserve_energy_ratio: 0.2,
            turnaround_buffer_m: 100,
            mode: document.getElementById('mode').value,
        };
        form.append('mission', JSON.stringify(mission));
        form.append('camera', document.getElementById('camera').value);
        form.append('uavs', document.getElementById('uavs').value);

        const dt = new Date(document.getElementById('startTime').value);
        form.append('start_time', dt.toISOString());

        const resp = await fetch('/plan', { method: 'POST', body: form });
        let data;
        const contentType = resp.headers.get('content-type') || '';
        if (contentType.includes('application/json')) {
            data = await resp.json();
        } else {
            data = { detail: await resp.text() };
        }
        if (!resp.ok) {
            let message;
            if (data.detail) {
                message = typeof data.detail === 'string' ? data.detail : JSON.stringify(data.detail, null, 2);
            } else {
                message = JSON.stringify(data, null, 2);
            }
            throw new Error(message);
        }

        await displayPlan(data.geojson);
        showAnalytics(data);
    } catch (err) {
        console.error(err);
        alert('Ошибка: ' + err.message);
    } finally {
        loader.classList.add('hidden');
    }
});

function showAnalytics(data) {
    const a = data.analytics;
    const html = `
        <p><strong>Режим:</strong> ${a.mode}</p>
        <p><strong>Всего времени:</strong> ${(a.total_time_s / 60).toFixed(1)} мин</p>
        <p><strong>Суммарный налёт:</strong> ${(a.total_flight_time_s / 60).toFixed(1)} мин</p>
        <p><strong>Вылетов:</strong> ${a.num_flights}</p>
        <p><strong>БВС:</strong> ${a.num_uavs}</p>
        <p><strong>Длина маршрутов:</strong> ${(a.total_length_m / 1000).toFixed(2)} км</p>
        <p><strong>Энергия:</strong> ${a.energy_used_wh.toFixed(1)} Вт·ч</p>
        ${data.warnings?.length ? `<p class="error">Предупреждения:<br/>${data.warnings.join('<br/>')}</p>` : ''}
        <details>
            <summary>Маршруты</summary>
            <pre>${data.flights.map(f => `${f.uav_name}: ${(f.duration_s/60).toFixed(1)} мин, ${(f.length_m/1000).toFixed(2)} км, старт ${f.start_time}`).join('\n')}</pre>
        </details>
    `;
    document.getElementById('analyticsContent').innerHTML = html;
    document.getElementById('analytics').classList.remove('hidden');
}
