from scipy import stats
import random
import math
import numpy as np

# =================================== CONSTANTS ==================================== #

DEBUG = True
HV = float('inf')
TF = 43200 # five years 2628000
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
    print(f"Drone charge time: {dct} minutes")
    return dct 

def non_det_prob(AB):
    det_prob = ((AB * 15000) / 4400000)
    det_prob = max(0.0, min(1.0, det_prob))
    return 1 - det_prob

def incident_det_prob(AB):
    
    R1 = random.random()
    R2 = random.random()
    PnoDet = non_det_prob(AB)
    
    if R1 < 0.527:
        return True
    else:
        if R2 < PnoDet:
            return False
        else:
            return True    

# ============================== AUXILIARY FUNCTIONS ============================== #

def calculate_pct(numerator, denominator):
    return numerator / denominator * 100

# ===================================== FDPs ====================================== #

def time_between_incidents():
    a = 0.7282550689399366
    loc = -2.919949629228323e-29
    scale = 337.1373264231768
    raw = stats.erlang.rvs(a, loc, scale)
    return max(1, int(math.ceil(raw)))

def incident_handling_time():
    c = 0.0101083090069761
    loc =10.004166144880617
    scale = 4.773199950454461
    raw = stats.wrapcauchy.rvs(c, loc, scale)
    return max(1, int(math.ceil(raw)))

def flight_time():
    a = 1.0089418307175206
    b = 1.450275616185169
    c = 2.631976999236329
    z = 0.30043146153130795
    loc = 1.6664699525947562
    scale = 81.87884462796703
    
    lower = 38
    upper = 45

    # CDF en los límites
    u_min = stats.gausshyper.cdf(lower, a, b, c, z, loc=loc, scale=scale)
    u_max = stats.gausshyper.cdf(upper, a, b, c, z, loc=loc, scale=scale)

    # Uniforme acotado
    u = np.random.uniform(u_min, u_max)

    # Inversa de la CDF (distribución truncada)
    raw = stats.gausshyper.ppf(u, a, b, c, z, loc=loc, scale=scale)

    print(f"Flight time: {raw} minutes")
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
    incident_detected = incident_det_prob(AB)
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
    else: 
        CIND += 1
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
    return 0 if CI == 0 else (CINC / CI * 100)

def undetected_incidents_pct(CIND, CI):
    print(f"Calculating Undetected Incidents Percentage...")
    print(f"CIND: {CIND}\nCI: {CI}")
    return 0 if CI == 0 else (CIND / CI * 100)

def delayed_patrol_pct(CPA, CP):
    print(f"Calculating Delayed Patrols Percentage...")
    print(f"CPA: {CPA}\nCP: {CP}")
    return 0 if CP == 0 else (CPA / CP * 100)

def monthly_cost(CBP, CA, DP, CBI, DI):
    print(f"Calculating Monthly Cost...")
    print(f"CBP: {CBP}\nCA: {CA}\nDP: {DP}\nCBI: {CBI}\nDI: {DI}")
    return (CBP + CA) * DP + CBI * DI

def calc_final_results(STOI, STOP, CINC, CIND, CI, CPA, CP, CBP, CA, DP, CBI, DI, T):
    PTOI_array = intervention_drone_idle_pct(STOI, T)
    PTOP_array = patrol_drone_idle_pct(STOP, T)
    PINC = uncovered_incidents_pct(CINC, CI)
    PIND = undetected_incidents_pct(CIND, CI)
    PPA = delayed_patrol_pct(CPA, CP)
    CM = monthly_cost(CBP, CA, DP, CBI, DI)

    return PTOI_array, PTOP_array, PINC, PIND, PPA, CM

# ================================== SIMULATION =================================== #

def simulation(DP,DI,AB,FS):
    print(f'\nStarting simulation with {DP} patrol drones and {DI} intervention drones...\n')

    print(f'\nPatrol drones will be dispatched every {FS} minutes.')
    
    CA = 0

    if AB == 72:
        sensor = "CMOS 4/3 Integrated Sensor"  
    elif AB == 110:
        sensor = "DL 18mm F2.8 Lens"
        CA = 120    
    elif AB == 138:
        sensor = "H20 Series Sensor"
        CA = 320
    else:
        sensor = "Unknown Sensor"
    
    print(f'\nPatrol drones will be equipped with {sensor} ({AB} meters).')
    
    CBP = 1500 # Costo Base Patrulla
    CBI = 4500  # Costo Base Intervención

    T, TPP, TPI, TCP_array ,TCI_array , STOP_array , STOI_array , CI, CP, CINC, CIND, CPA = set_initial_conditions(DP,DI)
    
    repeat = True

    while repeat:
       if DEBUG:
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

        time_val, priority, event = min(candidates, key=lambda x: (x[0], x[1]))
        
        if DEBUG:
            print(f"[SELECTED EVENT] Priority={priority} at T={time_val}")

        variables = event()
        
        if priority == 0:  # patrol Event
            T, TPP, TCP_array, STOP_array, CP, CPA = variables
        else:              # incident Event 
            T, TPI, TCI_array, STOI_array, CI, CINC, CIND = variables

        if T > TF:
            repeat = False
    
    PTOI_array, PROP_array, PINC, PIND, PPA, CM = calc_final_results(STOI_array, STOP_array, CINC, CIND, CI, CPA, CP, CBP, CA, DP, CBI, DI, T)
    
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

def main():

    scenarios = {
        "actual": {
            "DP": 3,
            "DI": 1,
            "AB": 72,
            "FS": 30
        },
        "more_cover": {
            "DP": 5,
            "DI": 1,
            "AB": 138,
            "FS": 15
        },
        "better_attention": {
            "DP": 3,
            "DI": 2,
            "AB": 110,
            "FS": 45
        },
        "balanced": {
            "DP": 4,
            "DI": 4,
            "AB": 138,
            "FS": 30
        }
    }
    scenario = scenarios["balanced"] 

    result = simulation(
        scenario["DP"],
        scenario["DI"],
        scenario["AB"],
        scenario["FS"]
    )

    print("\nSimulation Results:")
    for key, value in result.items():
        print(f"{key}: {value}")

if __name__ == "__main__":
    main()