import csv
import random
import json
import os
import xml.etree.ElementTree as ET
from distance.distance_type import DistanceType, calculate_distance


#######################
# ONE INSTANCE
#######################


def process_string_instance(instance_string, distance_type: DistanceType = None, vehicle_max_time=None,
                            vehicle_speed=None, vehicle_maximum_travel_distance=None, integer=False):
    try:
        if 'bhcvrp_instances' in instance_string:
            data = read_file_bh(instance_string, distance_type, vehicle_max_time, vehicle_speed,
                                vehicle_maximum_travel_distance, integer)
        elif 'hfvrp_instances' in instance_string:
            data = read_file_hf(instance_string, distance_type, vehicle_max_time, vehicle_speed,
                                vehicle_maximum_travel_distance, integer)
        elif 'bss_instances' in instance_string:
            data = read_file_bss(instance_string, distance_type, vehicle_max_time, vehicle_speed,
                                 vehicle_maximum_travel_distance, integer)
        elif 'mdcvrp_instances' in instance_string:
            data = read_file_md(instance_string, distance_type, vehicle_max_time, vehicle_speed,
                                vehicle_maximum_travel_distance, integer)
        elif 'tsp_instances' in instance_string:
            data = read_file_tsp(instance_string, distance_type, vehicle_max_time, vehicle_speed,
                                 vehicle_maximum_travel_distance, integer)
        elif 'evrp_instances' in instance_string:
            data = read_file_evrp(instance_string, distance_type, vehicle_max_time,
                                  vehicle_speed, vehicle_maximum_travel_distance, integer)
        else:
            data = read_file_tw(instance_string, distance_type, vehicle_max_time, vehicle_speed,
                                vehicle_maximum_travel_distance, integer)
        return {os.path.basename(instance_string): data}
    except Exception as error:
        print(f"Instance not found {instance_string}")
        raise


#######################
# DATA BSS
#######################


def read_file_bss(file, distance_type: DistanceType = None, vehicle_max_time=None, vehicle_speed=None,
                  vehicle_maximum_travel_distance=None, integer=False):
    with open(file, 'r') as file:
        json_data = json.load(file)
        locations = []
        for depot in json_data["depots"]:
            depot_coords = (depot["coordinate_x"], depot["coordinate_y"])
            locations.append(depot_coords)
        for bus_stop in json_data["bus_stops"]:
            bus_stop_coords = (bus_stop["coordinate_x"], bus_stop["coordinate_y"])
            locations.append(bus_stop_coords)
    result = get_distance_matrix(locations, distance_type, integer)
    return {
        "locations": locations,
        "distance_matrix": result['distance_matrix'],
        "num_vehicles": 6,
        "vehicle_capacities": [7, 7, 3, 5, 4, 6],
        "demands": [0, 2, 2, 2, 3, 3, 3, 3, 3],
        "depot": 0
    }


#######################
# DATA TSP
#######################

def read_file_tsp(file, distance_type: DistanceType = None, vehicle_max_time=None, vehicle_speed=None,
                  vehicle_maximum_travel_distance=None, integer=False):
    with open(file, "r") as f:
        lines = f.readlines()
        node_coord_section_index = lines.index("NODE_COORD_SECTION\n")
        locations = []
        for line in lines[node_coord_section_index + 1:]:
            if line.strip() == "EOF":
                break
            parts = line.split()
            x_coord = float(parts[1])
            y_coord = float(parts[2])
            locations.append((x_coord, y_coord))
    return {
        "locations": locations,
        "num_locations": len(locations),
        "num_vehicles": 1,
        "depot": 0
    }


#######################
# DATA CVRPMD
#######################

def read_file_md(file, distance_type: DistanceType = None, vehicle_max_time=None, vehicle_speed=None,
                 vehicle_maximum_travel_distance=None, integer=False):
    locations = []
    demands = []
    num_locations = 0
    starts = []
    ends = []
    with open(file, 'r') as f:
        lines = f.readlines()
        num_depots = int(lines[0].split()[0])
        num_vehicles = int(lines[0].split()[2])
        capacities = []
        for i in range(1, num_vehicles + 1):
            capacities.append(int(lines[i].strip()))
        temp_lines = []
        for line in lines[num_vehicles + 1:]:
            if len(line.strip()) > 0:
                temp_lines.append(line)
        for line in temp_lines:
            data = line.split()
            if len(data) >= 3:
                x_coord = float(data[1])
                y_coord = float(data[2])
                locations.append((x_coord, y_coord))
                if len(data) == 4:
                    demand = int(data[3])
                else:
                    demand = 0
                demands.append(demand)
                num_locations += 1
        depot_indices = temp_lines[-num_depots:]
        for line in depot_indices:
            data = line.split()
            if len(data) >= 3:
                depot_index = int(data[0]) - 1
                starts.append(depot_index)
                ends.append(depot_index)
    result = create_pd(num_locations, locations, distance_type, integer)
    return {
        "distance_matrix": result['distance_matrix'],
        "num_vehicles": num_vehicles,
        "vehicle_capacities": capacities,
        "demands": demands,
        "starts": starts,
        "ends": ends,
        "pickups_deliveries": result['pickups_deliveries'],
        "depot": 0
    }


#######################
# DATA HFVRP
#######################


def read_file_hf(file, distance_type: DistanceType = None, vehicle_max_time=None, vehicle_speed=None,
                 vehicle_maximum_travel_distance=None, integer=False):
    locations = []
    demands = []
    num_locations = 0
    with open(file, 'r') as f:
        lines = f.readlines()
        num_vehicles = int(lines[0].split()[0])
        capacities = list(map(int, lines[1].strip().split()))
        temp_lines = []
        for line in lines[1:]:
            if len(line.strip()) > 0:
                temp_lines.append(line)
        for line in temp_lines[1:]:
            data = line.split()
            if len(data) >= 3:
                x_coord = float(data[1])
                y_coord = float(data[2])
                locations.append((x_coord, y_coord))
                if len(data) == 4 and data[3]:
                    demand = int(float(data[3]))
                else:
                    demand = 0
                demands.append(demand)
                num_locations += 1
    result = create_pd(num_locations, locations, distance_type, integer)
    return {
        "distance_matrix": result['distance_matrix'],
        "num_vehicles": num_vehicles,
        "vehicle_capacities": capacities,
        "demands": demands,
        "pickups_deliveries": result['pickups_deliveries'],
        "depot": 0
    }


#######################
# DATA BHCVRP
#######################

def read_file_bh(file, distance_type: DistanceType = None, vehicle_max_time=None, vehicle_speed=None,
                 vehicle_maximum_travel_distance=None, integer=False):
    locations = []
    demands = []
    num_locations = 0
    with open(file, 'r') as f:
        lines = f.readlines()
        capacity = int(float(lines[0].split()[0]))
        num_vehicles = int(lines[0].split()[3])
        capacities = [capacity] * num_vehicles
        for line in lines[1:]:
            if len(line.strip()) == 0 or line.strip().startswith("EOF"):
                break
            data = line.split()
            if len(data) == 5:
                x_coord = float(data[1])
                y_coord = float(data[2])
                locations.append((x_coord, y_coord))
                demand = float(data[3]) if data[3] else 0
                demands.append(int(demand))
                num_locations += 1
    result = create_pd(num_locations, locations, distance_type, integer)
    return {"distance_matrix": result['distance_matrix'], "num_vehicles": num_vehicles,
            "vehicle_capacities": capacities,
            "demands": demands, "depot": 0, "pickups_deliveries": result['pickups_deliveries']}


#######################
# DATA VRPTW
#######################

def read_file_tw(file_path, distance_type: DistanceType = None, vehicle_max_time=None, vehicle_speed=None,
                 vehicle_maximum_travel_distance=None, integer=False):
    with open(file_path, 'r') as file:
        lines = file.readlines()
        num_vehicles, vehicle_capacities = map(int, lines[0].split())
        service_times = []
        locations = []
        demands = []
        time_windows = []
        for line in lines[2:]:
            parts = line.split()
            if len(parts) == 7:
                locations.append((int(parts[1]), int(parts[2])))
                demands.append(int(parts[3]))
                time_windows.append((int(parts[4]), int(parts[5])))
                service_times.append(int(parts[6]))
        result = get_distance_matrix(locations, distance_type, integer)
    return {
        "num_vehicles": num_vehicles,
        "vehicle_capacity": vehicle_capacities,
        "vehicle_capacities": [vehicle_capacities] * num_vehicles,
        "demands": demands,
        "distance_matrix": result['distance_matrix'],
        "locations": locations,
        "num_locations": result['num_locations'],
        "service_time": service_times,
        "time_windows": time_windows,
        "vehicle_max_distance": vehicle_maximum_travel_distance if vehicle_maximum_travel_distance else 1000,
        "vehicle_max_time": vehicle_max_time if vehicle_max_time else 1_500,
        "vehicle_speed": vehicle_speed if vehicle_speed else 5 * 60 / 3.6,
        "depot": 0
    }


def create_pd(num_locations, locations, distance_type, integer=False):
    all_ids = list(range(num_locations))
    all_ids.remove(0)
    random.shuffle(all_ids)
    pickups = all_ids[:num_locations // 2]
    deliveries = all_ids[num_locations // 2:]
    pickups_deliveries = [list(pair) for pair in zip(pickups, deliveries)]
    distance_matrix = []
    for i, coord1 in enumerate(locations):
        row = []
        for j, coord2 in enumerate(locations):
            if i == j:
                row.append(0)
            else:
                distance = calculate_distance(coord1, coord2, distance_type, integer)
                row.append(distance)
        distance_matrix.append(row)
    return {'pickups_deliveries': pickups_deliveries, 'distance_matrix': distance_matrix}


def get_distance_matrix(locations, distance_type, integer=False):
    num_locations = len(locations)
    distance_matrix = [[0] * num_locations for _ in range(num_locations)]
    for i in range(num_locations):
        for j in range(num_locations):
            if i != j:
                distance_matrix[i][j] = calculate_distance(locations[i], locations[j], distance_type, integer)
    return {'num_locations': num_locations, 'distance_matrix': distance_matrix}


#######################
# DATA EVRP
#######################

def _parse_evrp_txt(file_path):
    """
    Parsea una instancia EVRP en formato .txt con secciones:
        # PROBLEMA, # DEPOSITO, # CLIENTES, # ESTACIONES_DE_CARGA
    Devuelve (num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names).
    num_vehicles/vehicle_capacity quedan en None si no se encontró la sección PROBLEMA.
    """
    num_vehicles = None
    vehicle_capacity = None
    locations = []
    demands = []
    charging_stations = []
    charging_station_names = {}

    with open(file_path, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    for line in lines:
        line = line.strip()

        # Ignorar vacías y comentarios
        if not line or line.startswith('#'):
            continue

        fields = [f.strip() for f in line.split(',')]

        # ── PROBLEMA: "5,300"  →  flota y capacidad de MERCANCÍA ───────────
        if num_vehicles is None and len(fields) == 2:
            try:
                num_vehicles = int(fields[0])
                vehicle_capacity = int(fields[1])  # capacidad de mercancía
                # NOTA: vehicle_capacity NO se copia a fuel_capacity aquí ni nunca.
                continue
            except ValueError:
                pass

        # ── DEPÓSITO: "DEPOSITO,46.5,-72.0" ────────────────────────────────
        if fields[0] == 'DEPOSITO' and len(fields) >= 3:
            locations.append((float(fields[1]), float(fields[2])))
            demands.append(0)
            continue

        # ── CLIENTES: "C_001,46.124,-73.456,18" ────────────────────────────
        if fields[0].startswith('C_') and len(fields) >= 4:
            try:
                locations.append((float(fields[1]), float(fields[2])))
                demands.append(int(fields[3]))
                continue
            except ValueError:
                pass

        # ── ESTACIONES DE CARGA: "82842,Nissan Sorel-Tracy,46.024,-73.154,..."
        if len(fields) >= 4:
            try:
                int(fields[0])  # solo para validar que el id es numérico
                name = fields[1]
                lat = float(fields[2])
                lon = float(fields[3])

                node_index = len(locations)
                locations.append((lat, lon))
                demands.append(0)  # las estaciones no tienen demanda de mercancía
                charging_stations.append(node_index)
                charging_station_names[node_index] = name
                continue
            except (ValueError, IndexError):
                pass

    return num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names


def _parse_evrp_xml(file_path):
    """
    Parsea una instancia EVRP en formato .xml:
        <evrp_instance>
          <problema total_vehiculos="6" capacidad_vehiculo="150"/>
          <deposito latitud="45.5017" longitud="-73.5673"/>
          <clientes>
            <cliente id="C_001" latitud="45.5231" longitud="-73.5891" demanda="18"/>
            ...
          </clientes>
          <estaciones_de_carga>
            <estacion id="10001" nombre="..." latitud="45.5312" longitud="-73.5123"/>
            ...
          </estaciones_de_carga>
        </evrp_instance>
    """
    root = ET.parse(file_path).getroot()

    num_vehicles = vehicle_capacity = None
    problema = root.find('problema')
    if problema is not None:
        num_vehicles = int(problema.get('total_vehiculos'))
        vehicle_capacity = int(problema.get('capacidad_vehiculo'))

    locations = []
    demands = []
    charging_stations = []
    charging_station_names = {}

    deposito = root.find('deposito')
    if deposito is not None:
        locations.append((float(deposito.get('latitud')), float(deposito.get('longitud'))))
        demands.append(0)

    for cliente in root.findall('./clientes/cliente'):
        locations.append((float(cliente.get('latitud')), float(cliente.get('longitud'))))
        demands.append(int(cliente.get('demanda')))

    for estacion in root.findall('./estaciones_de_carga/estacion'):
        node_index = len(locations)
        locations.append((float(estacion.get('latitud')), float(estacion.get('longitud'))))
        demands.append(0)
        charging_stations.append(node_index)
        charging_station_names[node_index] = estacion.get('nombre', '')

    return num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names


def _parse_evrp_csv(file_path):
    """
    Parsea una instancia EVRP en formato .csv con una columna 'tipo' que discrimina
    cada fila (una sola tabla, sin secciones), con encabezado:
        tipo,id,latitud,longitud,demanda,nombre,total_vehiculos,capacidad_vehiculo

    Filas válidas de 'tipo': PROBLEMA, DEPOSITO, CLIENTE, ESTACION.
    """
    num_vehicles = vehicle_capacity = None
    locations = []
    demands = []
    charging_stations = []
    charging_station_names = {}

    with open(file_path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            tipo = (row.get('tipo') or '').strip().upper()

            if tipo == 'PROBLEMA':
                num_vehicles = int(row['total_vehiculos'])
                vehicle_capacity = int(row['capacidad_vehiculo'])
            elif tipo == 'DEPOSITO':
                locations.append((float(row['latitud']), float(row['longitud'])))
                demands.append(0)
            elif tipo == 'CLIENTE':
                locations.append((float(row['latitud']), float(row['longitud'])))
                demands.append(int(row['demanda']))
            elif tipo == 'ESTACION':
                node_index = len(locations)
                locations.append((float(row['latitud']), float(row['longitud'])))
                demands.append(0)
                charging_stations.append(node_index)
                charging_station_names[node_index] = row.get('nombre', '')

    return num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names


def _parse_evrp_json(file_path):
    """
    Parsea una instancia EVRP en formato .json:
        {
          "problema": {"total_vehiculos": 6, "capacidad_vehiculo": 150},
          "deposito": {"latitud": 45.5017, "longitud": -73.5673},
          "clientes": [{"id": "C_001", "latitud": 45.5231, "longitud": -73.5891, "demanda": 18}, ...],
          "estaciones_de_carga": [{"id": "10001", "nombre": "...", "latitud": 45.5312, "longitud": -73.5123}, ...]
        }
    """
    with open(file_path, encoding='utf-8') as f:
        data = json.load(f)

    num_vehicles = vehicle_capacity = None
    problema = data.get('problema')
    if problema is not None:
        num_vehicles = int(problema['total_vehiculos'])
        vehicle_capacity = int(problema['capacidad_vehiculo'])

    locations = []
    demands = []
    charging_stations = []
    charging_station_names = {}

    deposito = data.get('deposito')
    if deposito is not None:
        locations.append((float(deposito['latitud']), float(deposito['longitud'])))
        demands.append(0)

    for cliente in data.get('clientes', []):
        locations.append((float(cliente['latitud']), float(cliente['longitud'])))
        demands.append(int(cliente['demanda']))

    for estacion in data.get('estaciones_de_carga', []):
        node_index = len(locations)
        locations.append((float(estacion['latitud']), float(estacion['longitud'])))
        demands.append(0)
        charging_stations.append(node_index)
        charging_station_names[node_index] = estacion.get('nombre', '')

    return num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names


def _parse_vrprep_xml(file_path):
    """
    Parsea una instancia de la literatura en XML VRP-REP (Felipe et al., 2014):
        <instance>
          <network><nodes><node id="i" type="t"><cx/><cy/></node>...</nodes><links>...</links></network>
          <fleet><vehicle_profile number="K"><capacity>Q</capacity>...</vehicle_profile></fleet>
          <requests><request node="i"><quantity>q</quantity>...</request>...</requests>
        </instance>
    type 0 = depósito, 1 = cliente, 2 = estación de carga. El depósito puede ser cualquier id (en Felipe es el
    último), así que se reordena: depósito en 0, luego clientes y luego estaciones.
    Se ignoran <links> (longitudes ya redondeadas), tiempos de servicio, tecnologías de recarga y max_travel_time.
    """
    root = ET.parse(file_path).getroot()

    depot = None
    customers = []
    stations = []
    for node in root.findall('./network/nodes/node'):
        node_id = node.get('id')
        point = (float(node.findtext('cx')), float(node.findtext('cy')))
        node_type = node.get('type')
        if node_type == '0':
            depot = point
        elif node_type == '1':
            customers.append((node_id, point))
        elif node_type == '2':
            stations.append((node_id, point))

    quantities = {r.get('node'): float(r.findtext('quantity', '0')) for r in root.findall('./requests/request')}

    num_vehicles = vehicle_capacity = None
    profile = root.find('./fleet/vehicle_profile')
    if profile is not None:
        num_vehicles = int(profile.get('number'))
        vehicle_capacity = int(float(profile.findtext('capacity')))

    if depot is None:
        raise ValueError(f"No se encontró el depósito (node type=\"0\") en '{file_path}'.")

    locations = [depot]
    demands = [0]
    for node_id, point in customers:
        locations.append(point)
        demands.append(int(quantities.get(node_id, 0)))

    charging_stations = []
    charging_station_names = {}
    for node_id, point in stations:
        node_index = len(locations)
        locations.append(point)
        demands.append(0)
        charging_stations.append(node_index)
        charging_station_names[node_index] = f"CS_{node_id}"

    return num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names


def _parse_gvrp_txt(file_path):
    """
    Parsea una instancia GVRP de columnas fijas (conjuntos GVRP200/GVRP400):
        NN  NK  NR NTR    VEL    BMAX    CPOW TIMEMAX QMAX F0CHAR F0VEHIC   (cabecera, línea siguiente = valores)
        CUSTOMERS:        NO. XCOORD. YCOORD. DEMAND SERVICE_TIME
        RECHARGE POINTS:  NO. XCOORD. YCOORD. T0CHAR TECHNOLOGIES   (NO. 0 = depósito; el resto = estaciones)
        TECHNOLOGY KINDS: ...
    De la cabecera se usan NK (vehículos) y QMAX (capacidad). Se ignoran velocidad, batería (BMAX/CPOW se pasan
    como parámetros), tiempos de servicio y tecnologías de recarga.
    """
    with open(file_path, 'r', encoding='utf-8', errors='replace') as f:
        lines = [line.strip() for line in f]

    header = None
    customers = []
    recharge = []
    section = None
    for index, line in enumerate(lines):
        if not line:
            continue
        upper = line.upper()
        if upper.startswith('NN ') and header is None:
            names = line.split()
            values = lines[index + 1].split()
            header = dict(zip(names, values))
            continue
        if upper.startswith('CUSTOMERS:'):
            section = 'customers'
            continue
        if upper.startswith('RECHARGE POINTS:'):
            section = 'recharge'
            continue
        if upper.startswith('TECHNOLOGY KINDS:') or upper == 'END':
            section = None
            continue
        fields = line.split()
        if section is None or not fields or not fields[0].isdigit():
            continue  # líneas de títulos de columnas
        if section == 'customers' and len(fields) >= 4:
            customers.append(((float(fields[1]), float(fields[2])), int(float(fields[3]))))
        elif section == 'recharge' and len(fields) >= 3:
            recharge.append((int(fields[0]), (float(fields[1]), float(fields[2]))))

    num_vehicles = vehicle_capacity = None
    if header is not None:
        num_vehicles = int(float(header['NK']))
        vehicle_capacity = int(float(header['QMAX']))

    depot = next((point for number, point in recharge if number == 0), None)
    if depot is None:
        raise ValueError(f"No se encontró el depósito (RECHARGE POINTS, NO. 0) en '{file_path}'.")

    locations = [depot]
    demands = [0]
    for point, demand in customers:
        locations.append(point)
        demands.append(demand)

    charging_stations = []
    charging_station_names = {}
    for number, point in recharge:
        if number == 0:
            continue
        node_index = len(locations)
        locations.append(point)
        demands.append(0)
        charging_stations.append(node_index)
        charging_station_names[node_index] = f"CS_{number}"

    return num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names


_EVRP_PARSERS = {
    '.txt': _parse_evrp_txt,
    '.xml': _parse_evrp_xml,
    '.csv': _parse_evrp_csv,
    '.json': _parse_evrp_json,
}


def _select_evrp_parser(file_path, ext):
    """Elige el lector por el contenido: un mismo formato (XML o TXT) puede organizar los datos de otra forma
    en las instancias de la literatura."""
    if ext == '.xml':
        if ET.parse(file_path).getroot().tag == 'instance':
            return _parse_vrprep_xml
    elif ext == '.txt':
        with open(file_path, 'r', encoding='utf-8', errors='replace') as f:
            head = f.read(2000)
        if '$ DATA SECTIONS' in head or 'CUSTOMERS:' in head:
            return _parse_gvrp_txt
    return _EVRP_PARSERS.get(ext)


def read_file_evrp(file_path, distance_type=None, vehicle_max_time=None,
                   vehicle_speed=None, vehicle_maximum_travel_distance=None, integer=False):
    """
    Lee una instancia EVRP. Formatos soportados (según la extensión del archivo):
        .txt  → secciones '# PROBLEMA', '# DEPOSITO', '# CLIENTES', '# ESTACIONES_DE_CARGA'
        .xml  → etiquetas <problema>, <deposito>, <clientes>/<cliente>, <estaciones_de_carga>/<estacion>
        .csv  → una tabla con columna 'tipo' (PROBLEMA, DEPOSITO, CLIENTE, ESTACION)
        .json → claves 'problema', 'deposito', 'clientes', 'estaciones_de_carga'
    Los cuatro formatos describen los mismos datos; ver los parsers _parse_evrp_* para el detalle.
    Instancias de la literatura (se detectan por el contenido, ver _select_evrp_parser):
        .xml con raíz <instance> → XML VRP-REP de Felipe et al. (_parse_vrprep_xml)
        .txt con 'CUSTOMERS:'    → TXT de columnas fijas de GVRP (_parse_gvrp_txt)

    Parámetros de batería eléctrica (OBLIGATORIOS, no tienen relación con la
    carga de mercancía del vehículo):
        vehicle_maximum_travel_distance → fuel_capacity        (unidades de energía)
        vehicle_speed                   → fuel_consumption_rate (energía / km)

    Parámetros leídos del archivo (carga de mercancía):
        num_vehicles      → número de vehículos de la flota
        vehicle_capacity  → capacidad máxima de mercancía por vehículo

    SEPARACIÓN EXPLÍCITA:
        'vehicle_capacity' (mercancía)  ≠  'fuel_capacity' (batería eléctrica)
        Nunca se copian ni mezclan entre sí.
    """

    # ── Parámetros de batería: DEBEN venir del llamador, no del archivo ────
    # Si no se pasan, se lanza un error claro en lugar de usar un default
    # silencioso que podría confundirse con vehicle_capacity.
    if vehicle_maximum_travel_distance is None:
        raise ValueError(
            "Debes pasar 'vehicle_maximum_travel_distance' (capacidad de batería en km). "
            "Este valor es independiente de la capacidad de carga de mercancía del vehículo."
        )
    if vehicle_speed is None:
        raise ValueError(
            "Debes pasar 'vehicle_speed' (tasa de consumo de batería en energía/km). "
            "Este valor es independiente de la capacidad de carga de mercancía del vehículo."
        )

    # Nombres explícitos para que nunca haya ambigüedad en el resto del código
    fuel_capacity = int(vehicle_maximum_travel_distance)  # batería eléctrica
    fuel_consumption_rate = float(vehicle_speed)  # consumo eléctrico

    ext = os.path.splitext(file_path)[1].lower()
    parser = _select_evrp_parser(file_path, ext) if ext in _EVRP_PARSERS else None
    if parser is None:
        raise ValueError(
            f"Formato de instancia EVRP no soportado: '{ext}' (archivo '{file_path}'). "
            f"Formatos disponibles: {', '.join(sorted(_EVRP_PARSERS))}."
        )

    # ── Variables de carga de mercancía (vienen del archivo) ───────────────
    # ↑ NUNCA se asignan a fuel_capacity
    num_vehicles, vehicle_capacity, locations, demands, charging_stations, charging_station_names = parser(file_path)

    # ── Validaciones post-lectura ───────────────────────────────────────────
    if num_vehicles is None or vehicle_capacity is None:
        raise ValueError(
            f"No se encontró la sección PROBLEMA (total de vehículos y capacidad) en '{file_path}'."
        )

    # Advertencia explícita si la instancia es infactible por capacidad de mercancía
    num_clients = len(locations) - len(charging_stations) - 1  # -1 por depósito
    total_demand = sum(demands[1: num_clients + 1])
    total_capacity = num_vehicles * vehicle_capacity
    if total_demand > total_capacity:
        import warnings
        warnings.warn(
            f"INSTANCIA INFACTIBLE por capacidad de mercancía: "
            f"demanda total ({total_demand}) > capacidad de flota "
            f"({num_vehicles} × {vehicle_capacity} = {total_capacity}). "
            f"Déficit: {total_demand - total_capacity} unidades. "
            f"Algunos clientes serán descartados. "
            f"Revisa num_vehicles o vehicle_capacity en el archivo de instancia.",
            stacklevel=2,
        )

    # ── Matriz de distancias (y de tiempo, solo disponible con OSRM) ─────────
    num_locations = len(locations)
    time_matrix = None
    if distance_type == DistanceType.OSRM:
        # Una sola llamada bulk al servicio /table de OSRM para toda la matriz.
        # No se puede usar calculate_distance() aquí (ver distance/osrm_client.py).
        from distance.osrm_client import get_osrm_matrix
        osrm_result = get_osrm_matrix(locations)
        distance_matrix = osrm_result['distance_matrix']
        time_matrix = osrm_result['time_matrix']
    else:
        distance_matrix = [[0] * num_locations for _ in range(num_locations)]
        for ii in range(num_locations):
            for jj in range(num_locations):
                if ii != jj:
                    distance_matrix[ii][jj] = calculate_distance(
                        locations[ii], locations[jj], distance_type, integer
                    )

    # ── Retorno: claves de batería y mercancía claramente separadas ─────────
    return {
        # — Flota y carga de MERCANCÍA (del archivo) —
        "num_vehicles": num_vehicles,
        "vehicle_capacity": vehicle_capacity,
        "vehicle_capacities": [vehicle_capacity] * num_vehicles,

        # — Batería ELÉCTRICA (de los parámetros del llamador) —
        "fuel_capacity": fuel_capacity,  # ← NUNCA = vehicle_capacity
        "fuel_consumption_rate": fuel_consumption_rate,

        # — Topología —
        "locations": locations,
        "num_locations": num_locations,
        "demands": demands,
        "depot": 0,
        "distance_matrix": distance_matrix,
        "time_matrix": time_matrix,  # None salvo cuando distance_type == DistanceType.OSRM
        "charging_stations": charging_stations,
        "charging_station_names": charging_station_names,
    }
