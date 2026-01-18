from scipy import stats
import random
import math

HV = float('inf')
security_waiting_time_I = 30  # minutes 
security_waiting_time_P = 20  # minutes 

# ================================== SUBROUTINES ================================== #

def min_tc_max_sto(TC, STO):
    if not TC: raise ValueError("empty array")
    if not STO: raise ValueError("empty array")
    min_val = HV; pos = 0
    for i, v in enumerate(TC):
        if v < min_val:
            min_val = v
            pos = i
        elif v == min_val:
            if STO[i] > STO[pos]:
                pos = i    
    return pos
        

def drone_charge_time(flight_time, security_waiting_time, pct):
    rb = 100 - (flight_time * pct)                  # remaining battery
    dct = (100 - rb) * pct + security_waiting_time  # drone charge time
    return dct 

def non_det_prob(AB):
    det_prob = [(AB * 17_000) / 4_400_000] * 0.473
    return 1 - det_prob

def incident_det_prob(AB, CIND):
    
    R1 = random.random()
    R2 = random.random()
    PnoDet = non_det_prob(AB)
    
    if R1 < 0.527:
        return True
    else:
        if R2 < PnoDet:
            CIND += 1
            return False
        else:
            return True    

# ============================== AUXILIARY FUNCTIONS ============================== #

def calculate_pct(numerator, denominator):
    return numerator / denominator * 100

# ===================================== FDPs ====================================== #

def time_between_incidents():
    b = 4.044584632962318e-09
    c = 981.0519628917903
    loc = -0.8132221914910303
    scale = 0.8132221886765629
    raw = stats.truncpareto.rvs(b, c, loc, scale)
    return max(1, int(math.ceil(raw)))

def incident_handling_time():
    c = 0.0101083090069761
    loc =10.004166144880617
    scale = 4.773199950454461
    raw = stats.wrapcauchy.rvs(c, loc, scale)
    return max(1, int(math.ceil(raw)))

def flight_time():
    a = 1.0796097990087736
    b = 0.9883988706118508
    c = 1.1032013649157717
    z = 0.9915278871035587
    loc = 49.99775688771051
    scale = 15.002243112289493
    raw = stats.gausshyper.rvs(a, b, c, z, loc, scale)
    return max(1, int(math.ceil(raw)))

def discharge_rate_patrol():
    a = 1.0293330737154318
    b = 1.1652832802414712
    loc = 1.8004633372542524
    scale = 0.6999152061259953
    raw = stats.beta.rvs(a, b, loc, scale)
    return max(0, int(math.floor(raw)))

def discharge_rate_incident():
    b = 4.006498686176488
    c = 1.2965678008659318
    loc = -3.6274241959579987
    scale = 5.727497061664321
    raw = stats.truncpareto.rvs(b, c, loc, scale)
    return max(1, int(math.ceil(raw)))

# ============================== INITIAL CONDITIONS =============================== #

def create_array_0(M):
    return [0]*M

def set_initial_conditions(P,I):
    T= 0
    TPP=0
    TPI=0
    TCP_array = create_array_0(P)
    TCI_array = create_array_0(I)
    STOP_array = create_array_0(P)
    STOI_array = create_array_0(I)
    CI=0
    CP=0
    CINC=0
    CIND=0
    CPA=0
    return T, TPP, TPI, TCP_array, TCI_array, STOP_array, STOI_array, CI, CP, CINC, CIND, CPA

# ==================================== EVENTS ===================================== #

def incident(T, TPI, TCI_array ,STOI_array , CI, CINC, AB, CIND):
    T= TPI
    II=time_between_incidents()
    TPI= T + II
    incident_detected = incident_det_prob(AB, CIND)
    CI += 1 #contador de incidentes
    if incident_detected:
        PDBI=discharge_rate_incident()
        TA = incident_handling_time()
        TDCI = drone_charge_time(TA, security_waiting_time_I, PDBI)
        i = min_tc_max_sto(TCI_array, STOI_array)
        if T>= TCI_array[i]:
            STOI_array[i] +=  T - TCI_array[i]
            TCI_array[i]= T + TA + TDCI
        else:
            TE = TCI_array[i] - T
            if TE <=10: #maximo tiempo de espera permitido
                TCI_array[i] = TCI_array[i] + TA + TDCI
            else:
                CINC += 1
    return T, TPI, TCI_array ,STOI_array , CI, CINC, CIND

def drone_patrol(T, TPP, TCP_array ,STOP_array , CP, CPA, FS):
    T= TPP
    TPP= T + FS
    TVP = flight_time()
    PDBP=discharge_rate_patrol()
    TDCP= drone_charge_time(TVP, security_waiting_time_P, PDBP)
    CP += 1  #contador de patrullas
    i = min_tc_max_sto(TCP_array, STOP_array)
    if T>= TCP_array[i]:
        STOP_array[i] +=  T - TCP_array[i]
        TCP_array[i]= T + TVP + TDCP
    else:
        TPP+= TCP_array[i] - T
        TCP_array[i] = TCP_array[i] + TVP + TDCP
        CPA += 1
    return T, TPP, TCP_array, STOP_array, CP, CPA

# ==================================== RESULTS ==================================== #

def intervention_drone_idle_pct(STOI, T):
    print(f"Calculating Intervention Drone Idle Percentage...")
    print(f"T: {T}")
    result = [
        calculate_pct(stoi, T) for stoi in STOI
    ]
    return result

def patrol_drone_idle_pct(STOP, T):
    print(f"Calculating Patrol Drone Idle Percentage...")
    print(f"T: {T}")
    result = [
        calculate_pct(stop, T) for stop in STOP
    ]
    return result

def uncovered_incidents_pct(CINC, CI):
    print(f"Calculating Uncovered Incidents Percentage...")
    print(f"CINC: {CINC}\nCI: {CI}")
    return (CINC/CI * 100)

def undetected_incidents_pct(CIND, CI):
    print(f"Calculating Undetected Incidents Percentage...")
    print(f"CINC: {CIND}\nCI: {CI}")
    return (CIND/CI * 100)

def delayed_patrol_pct(CPA, CP):
    print(f"Calculating Delayed Patrols Percentage...")
    print(f"CPA: {CPA}\nCP: {CP}")
    return (CPA/CP * 100)

def monthly_cost(CBP, CA, DP, CBI, DI):
    print(f"Calculating Monthly Cost...")
    print(f"CBP: {CBP}\nCA: {CA}\nDP: {DP}\nCBI: {CBI}\nDI: {DI}")
    return (CBP + CA) * DP + CBI * DI

def calc_final_results(STOI, STOP, CINC, CI, CPA, CP, CBP, CA, DP, CBI, DI, T):
    PTOI_array = intervention_drone_idle_pct(STOI, T)
    PROP_array = patrol_drone_idle_pct(STOP, T)
    PINC = undetected_incidents_pct(CINC, CI)
    PIND = uncovered_incidents_pct(CINC, CI)
    PPA = delayed_patrol_pct(CPA, CP)
    CM = monthly_cost(CBP, CA, DP, CBI, DI)

    return PTOI_array, PROP_array, PINC, PIND, PPA, CM

# ================================== SIMULATION =================================== #

def simulation(CP,CI,AB,FS):
    print(f'\nStarting simulation with {CP} patrol drones and {CI} intervention drones...\n')

    T, TPP, TPI, TCP_array ,TCI_array , STOP_array , STOI_array , CI, CP, CINC, CIND, CPA = set_initial_conditions(CP,CI)

    repeat = True

    while repeat:


        if T >= TF:
            repeat = False

# ===================================== MAIN ====================================== #
from scipy import stats
import random
import math

HV = float('inf')
security_waiting_time_I = 30  # minutes 
security_waiting_time_P = 20  # minutes 

# ================================== SUBROUTINES ================================== #

def min_tc_max_sto(TC, STO):
    if not TC: raise ValueError("empty array")
    if not STO: raise ValueError("empty array")
    min_val = HV; pos = 0
    for i, v in enumerate(TC):
        if v < min_val:
            min_val = v
            pos = i
        elif v == min_val:
            if STO[i] > STO[pos]:
                pos = i    
    return pos
        

def drone_charge_time(flight_time, security_waiting_time, pct):
    rb = 100 - (flight_time * pct)                  # remaining battery
    dct = (100 - rb) * pct + security_waiting_time  # drone charge time
    return dct 

def non_det_prob(AB):
    det_prob = [(AB * 17_000) / 4_400_000] * 0.473
    return 1 - det_prob

def incident_det_prob(AB, CIND):
    
    R1 = random.random()
    R2 = random.random()
    PnoDet = non_det_prob(AB)
    
    if R1 < 0.527:
        return True
    else:
        if R2 < PnoDet:
            CIND += 1
            return False
        else:
            return True    

# ============================== AUXILIARY FUNCTIONS ============================== #

def calculate_pct(numerator, denominator):
    return numerator / denominator * 100

# ===================================== FDPs ====================================== #

def time_between_incidents():
    b = 4.044584632962318e-09
    c = 981.0519628917903
    loc = -0.8132221914910303
    scale = 0.8132221886765629
    raw = stats.truncpareto.rvs(b, c, loc, scale)
    return max(1, int(math.ceil(raw)))

def incident_handling_time():
    c = 0.0101083090069761
    loc =10.004166144880617
    scale = 4.773199950454461
    raw = stats.wrapcauchy.rvs(c, loc, scale)
    return max(1, int(math.ceil(raw)))

def flight_time():
    a = 1.0796097990087736
    b = 0.9883988706118508
    c = 1.1032013649157717
    z = 0.9915278871035587
    loc = 49.99775688771051
    scale = 15.002243112289493
    raw = stats.gausshyper.rvs(a, b, c, z, loc, scale)
    return max(1, int(math.ceil(raw)))

def discharge_rate_patrol():
    a = 1.0293330737154318
    b = 1.1652832802414712
    loc = 1.8004633372542524
    scale = 0.6999152061259953
    raw = stats.beta.rvs(a, b, loc, scale)
    return max(0, int(math.floor(raw)))

def discharge_rate_incident():
    b = 4.006498686176488
    c = 1.2965678008659318
    loc = -3.6274241959579987
    scale = 5.727497061664321
    raw = stats.truncpareto.rvs(b, c, loc, scale)
    return max(1, int(math.ceil(raw)))

# ============================== INITIAL CONDITIONS =============================== #

def create_array_0(M):
    return [0]*M

def set_initial_conditions(P,I):
    T= 0
    TPP=0
    TPI=0
    TCP_array = create_array_0(P)
    TCI_array = create_array_0(I)
    STOP_array = create_array_0(P)
    STOI_array = create_array_0(I)
    CI=0
    CP=0
    CINC=0
    CIND=0
    CPA=0
    return TPP, TPI, TCP_array, TCI_array, STOP_array, STOI_array, CI, CP, CINC, CIND, CPA

# ==================================== EVENTS ===================================== #

def incident(T, TPI, TCI_array ,STOI_array , CI, CINC, AB, CIND):
    T= TPI
    II=time_between_incidents()
    TPI= T + II
    incident_detected = incident_det_prob(AB, CIND)
    CI += 1 #contador de incidentes
    if incident_detected:
        PDBI=discharge_rate_incident()
        TA = incident_handling_time()
        TDCI = drone_charge_time(TA, security_waiting_time_I, PDBI)
        i = min_tc_max_sto(TCI_array, STOI_array)
        if T>= TCI_array[i]:
            STOI_array[i] +=  T - TCI_array[i]
            TCI_array[i]= T + TA + TDCI
        else:
            TE = TCI_array[i] - T
            if TE <=10: #maximo tiempo de espera permitido
                TCI_array[i] = TCI_array[i] + TA + TDCI
            else:
                CINC += 1
    return T, TPI, TCI_array ,STOI_array , CI, CINC, CIND

def drone_patrol(T, TPP, TCP_array ,STOP_array , CP, CPA, FS):
    T= TPP
    TPP= T + FS
    TVP = flight_time()
    PDBP=discharge_rate_patrol()
    TDCP= drone_charge_time(TVP, security_waiting_time_P, PDBP)
    CP += 1  #contador de patrullas
    i = min_tc_max_sto(TCP_array, STOP_array)
    if T>= TCP_array[i]:
        STOP_array[i] +=  T - TCP_array[i]
        TCP_array[i]= T + TVP + TDCP
    else:
        TPP+= TCP_array[i] - T
        TCP_array[i] = TCP_array[i] + TVP + TDCP
        CPA += 1
    return T, TPP, TCP_array, STOP_array, CP, CPA

# ==================================== RESULTS ==================================== #

def intervention_drone_idle_pct(STOI, T):
    print(f"Calculating Intervention Drone Idle Percentage...")
    print(f"T: {T}")
    result = [
        calculate_pct(stoi, T) for stoi in STOI
    ]
    return result

def patrol_drone_idle_pct(STOP, T):
    print(f"Calculating Patrol Drone Idle Percentage...")
    print(f"T: {T}")
    result = [
        calculate_pct(stop, T) for stop in STOP
    ]
    return result

def uncovered_incidents_pct(CINC, CI):
    print(f"Calculating Uncovered Incidents Percentage...")
    print(f"CINC: {CINC}\nCI: {CI}")
    return (CINC/CI * 100)

def undetected_incidents_pct(CIND, CI):
    print(f"Calculating Undetected Incidents Percentage...")
    print(f"CINC: {CIND}\nCI: {CI}")
    return (CIND/CI * 100)

def delayed_patrol_pct(CPA, CP):
    print(f"Calculating Delayed Patrols Percentage...")
    print(f"CPA: {CPA}\nCP: {CP}")
    return (CPA/CP * 100)

def monthly_cost(CBP, CA, DP, CBI, DI):
    print(f"Calculating Monthly Cost...")
    print(f"CBP: {CBP}\nCA: {CA}\nDP: {DP}\nCBI: {CBI}\nDI: {DI}")
    return (CBP + CA) * DP + CBI * DI

def calc_final_results(STOI, STOP, CINC, CI, CPA, CP, CBP, CA, DP, CBI, DI, T):
    PTOI_array = intervention_drone_idle_pct(STOI, T)
    PROP_array = patrol_drone_idle_pct(STOP, T)
    PINC = undetected_incidents_pct(CINC, CI)
    PIND = uncovered_incidents_pct(CINC, CI)
    PPA = delayed_patrol_pct(CPA, CP)
    CM = monthly_cost(CBP, CA, DP, CBI, DI)

    return PTOI_array, PROP_array, PINC, PIND, PPA, CM

# ================================== SIMULATION =================================== #

def simulation(DP,DI,AB,FS):
    print(f'\nStarting simulation with {DP} patrol drones and {DI} intervention drones...\n')

    print(f'\nPatrol drones will be dispatched every {FS} minutes.')
    
    if AB == 72:
        sensor = "CMOS 4/3 Integrated Sensor"
    elif AB == 110:
        sensor = "DL 18mm F2.8 Lens"
    elif AB == 138:
        sensor = "H20 Series Sensor"
    else:
        sensor = "Unknown Sensor"
    
    print(f'\nPatrol drones will be equipped with {sensor} ({AB} meters).')

    T, TPP, TPI, TCP_array ,TCI_array , STOP_array , STOI_array , CI, CP, CINC, CIND, CPA = set_initial_conditions(CP,CI)

    repeat = True

    while repeat:
        
        # TODO - Complete

        print(f"\nT={T} | TPP={TPP} | TPI={TPI}")
        print(f"CI={CI} | CP={CP} | CINC={CINC} | CIND={CIND} | CPA={CPA}")
        print(f"TCP_array: {TCP_array}")
        print(f"TCI_array: {TCI_array}")
        print(f"STOP_array: {STOP_array}")
        print(f"STOI_array: {STOI_array}\n")

        candidates = [
            (TPP, 0, lambda: drone_patrol(T, TPP, TCP_array, STOP_array, CP, CPA, FS)),
            (TPI, 1, lambda: incident(T, TPI, TCI_array, STOI_array, CI, CINC, AB, CIND))
        ]

        # TODO - Complete

        if T >= TF:
            repeat = False
    
    PTOI_array, PROP_array, PINC, PIND, PPA, CM = calc_final_results(STOI_array, STOP_array, CINC, CI, CPA, CP, CBP, CA)
    return {
        'INTERVENTION DRONES':DI,
        'PATROL DRONES':DP,
        'SENSOR RANGE (m)':AB,
        'PATROL FREQUENCY (min)':FS,
        **{f'PTOI_{i+1}': val for i, val in enumerate(PTOI_array)},
        **{f'PTOP_{i+1}': val for i, val in enumerate(PROP_array)},
        'PINC':PINC,
        'PIND':PIND,
        'PPA':PPA,
        'CM':CM
    }

# ===================================== MAIN ====================================== #
