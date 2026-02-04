from scipy import stats
import random
import math
import numpy as np

# =================================== CONSTANTS ==================================== #

DEBUG = False
HV = float('inf')
TF = 2628000                      # five years 2628000
security_waiting_time_I = 30    # minutes 
security_waiting_time_P = 20    # minutes
i_drone_charge_rate = 1.6       # % per minute
p_drone_charge_rate = 1.25      # % per minute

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

def i_drone_charge_time(flight_time, pct):
    consumed_battery = flight_time * pct                                        # battery consumed
    dct = consumed_battery * i_drone_charge_rate + security_waiting_time_I      # drone charge time
    return int(dct)

def p_drone_charge_time(flight_time, pct):
    consumed_battery = flight_time * pct                                        # battery consumed
    dct = consumed_battery * p_drone_charge_rate + security_waiting_time_P      # drone charge time
    return int(dct)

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
    raw = stats.gamma.rvs(a, loc, scale)
    return max(1, int(math.ceil(raw)))

def incident_handling_time():
    a = 1.0065719468391285
    loc = 10.004148693385131
    scale = 109.9955124115118

    upper = 41

    u_min = stats.powerlaw.cdf(loc, a, loc=loc, scale=scale)
    u_max = stats.powerlaw.cdf(upper, a, loc=loc, scale=scale)

    u = np.random.uniform(u_min, u_max)
    raw = stats.powerlaw.ppf(u, a, loc=loc, scale=scale)
    return int(raw)


def flight_time():
    a = 1.0089418307175206
    b = 1.450275616185169
    c = 2.631976999236329
    z = 0.30043146153130795
    loc = 1.6664699525947562
    scale = 81.87884462796703
    
    lower = 38
    upper = 45

    u_min = stats.gausshyper.cdf(lower, a, b, c, z, loc=loc, scale=scale)
    u_max = stats.gausshyper.cdf(upper, a, b, c, z, loc=loc, scale=scale)

    u = np.random.uniform(u_min, u_max)
    raw = stats.gausshyper.ppf(u, a, b, c, z, loc=loc, scale=scale)

    return max(1, int(math.ceil(raw)))


def discharge_rate_patrol():
    a = 1.551098217304939
    loc = -1.2892834888568554
    scale = 5.609751839910874

    lower = 1.8
    upper = 2.0

    u_min = stats.alpha.cdf(lower, a, loc=loc, scale=scale)
    u_max = stats.alpha.cdf(upper, a, loc=loc, scale=scale)

    u = np.random.uniform(u_min, u_max)
    raw = stats.alpha.ppf(u, a, loc=loc, scale=scale)
    return raw

def discharge_rate_incident():
    c = 2.304260940632176
    d = 0.4653897939523137
    loc = 2.2354003437135417e-06
    scale = 1.1720085657420807

    lower = 1.8
    upper = 2.5

    u_min = stats.burr.cdf(lower, c, d, loc=loc, scale=scale)
    u_max = stats.burr.cdf(upper, c, d, loc=loc, scale=scale)

    u = np.random.uniform(u_min, u_max)
    raw = stats.burr.ppf(u, c, d, loc=loc, scale=scale)
    return raw

# ============================== INITIAL CONDITIONS =============================== #

def create_array_0(M):
    return [0]*M

def set_initial_conditions(P, I):
    T = 0
    TPP = 0
    TPI = 0
    TCP_array = create_array_0(P)
    TCI_array = create_array_0(I)
    STOP_array = create_array_0(P)
    STOI_array = create_array_0(I)
    STVP = 0  
    CI = 0
    CP = 0
    CINC = 0
    CIND = 0
    CPA = 0
    STA = 0
    return T, TPP, TPI, TCP_array, TCI_array, STOP_array, STOI_array, STVP, CI, CP, CINC, CIND, CPA, STA

# ==================================== EVENTS ===================================== #

def incident(T, TPI, TCI_array, STOI_array, CI, CINC, AB, CIND):
    T = TPI
    II = time_between_incidents()
    TPI = T + II
    incident_detected = incident_det_prob(AB)
    CI += 1  # contador de incidentes
    if incident_detected:
        PDBI = discharge_rate_incident()
        TA = incident_handling_time()
        TDCI = i_drone_charge_time(TA, PDBI)
        i = min_tc_max_sto(TCI_array, STOI_array)
        if T >= TCI_array[i]:
            STOI_array[i] += T - TCI_array[i]
            TCI_array[i] = T + TA + TDCI
        else:
            TE = TCI_array[i] - T
            if TE <= 10:  # maximo tiempo de espera permitido
                TCI_array[i] = TCI_array[i] + TA + TDCI
            else:
                CINC += 1
    else: 
        CIND += 1
    return T, TPI, TCI_array, STOI_array, CI, CINC, CIND

def drone_patrol(T, TPP, TCP_array, STOP_array, CP, CPA, FS, STA, STVP):
    T = TPP
    TPP = T + FS 
    
    TVP = flight_time()
    PDBP = discharge_rate_patrol()
    TDCP = p_drone_charge_time(TVP, PDBP)
    
    CP += 1  # contador de patrullas
    STVP += TVP 
    
    j = min_tc_max_sto(TCP_array, STOP_array)
    
    if T >= TCP_array[j]:
        STOP_array[j] += T - TCP_array[j]
        TCP_array[j] = T + TVP + TDCP
    else:
        TA = TCP_array[j] - T
        STA += TA  
        CPA += 1   
        TCP_array[j] = TCP_array[j] + TVP + TDCP
    
    return T, TPP, TCP_array, STOP_array, CP, CPA, STA, STVP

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

def average_delayed_patrol_time(STA, CPA):
    print(f"Calculating Average Delayed Patrol Time...")
    print(f"STA: {STA}\nCPA: {CPA}")
    return 0 if CPA == 0 else (STA / CPA)

def delay_time_pct(STA, T):
    print(f"Calculating Delay Time Percentage...")
    print(f"STA: {STA}\nT: {T}")
    return calculate_pct(STA, T)

def non_patrol_time_pct(STVP, T):
    print(f"Calculating Non Patrol Time Percentage...")
    print(f"STVP: {STVP}\nT: {T}")
    return 100 - calculate_pct(STVP, T)

def monthly_cost(CBP, CA, DP, CBI, DI):
    print(f"Calculating Monthly Cost...")
    print(f"CBP: {CBP}\nCA: {CA}\nDP: {DP}\nCBI: {CBI}\nDI: {DI}")
    return (CBP + CA) * DP + CBI * DI

def calc_final_results(STOI, STOP, CINC, CIND, CI, CPA, CP, CBP, CA, DP, CBI, DI, T, STA, STVP):
    PTOI_array = intervention_drone_idle_pct(STOI, T)
    PTOP_array = patrol_drone_idle_pct(STOP, T)
    PINC = uncovered_incidents_pct(CINC, CI)
    PIND = undetected_incidents_pct(CIND, CI)
    PPA = delayed_patrol_pct(CPA, CP)
    PTPA = average_delayed_patrol_time(STA, CPA)
    PTA = delay_time_pct(STA, T)      
    PTSP = non_patrol_time_pct(STVP, T)   
    CM = monthly_cost(CBP, CA, DP, CBI, DI)

    return PTOI_array, PTOP_array, PINC, PIND, PPA, PTPA, PTA, PTSP, CM

# ================================== SIMULATION =================================== #

def simulation(DP, DI, AB, FS):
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

    CBP = 1500  # Costo Base Patrulla
    CBI = 4500  # Costo Base Intervención

    T, TPP, TPI, TCP_array, TCI_array, STOP_array, STOI_array, STVP, CI, CP, CINC, CIND, CPA, STA = set_initial_conditions(DP, DI)

    repeat = True

    while repeat:

        if DEBUG:
            print(f"\nT={T} | TPP={TPP} | TPI={TPI}")
            print(f"CI={CI} | CP={CP} | CINC={CINC} | CIND={CIND} | CPA={CPA}")
            print(f"TCP_array: {TCP_array}")
            print(f"TCI_array: {TCI_array}")
            print(f"STOP_array: {STOP_array}")
            print(f"STOI_array: {STOI_array}")
            print(f"STVP: {STVP}\n")

        if TPP <= TPI:  # Patrol event
            if DEBUG:
                print(f"[SELECTED EVENT] Priority=0 at T={TPP}")
            T, TPP, TCP_array, STOP_array, CP, CPA, STA, STVP = drone_patrol(
                T, TPP, TCP_array, STOP_array, CP, CPA, FS, STA, STVP
            )
        else:  # Incident event
            if DEBUG:
                print(f"[SELECTED EVENT] Priority=1 at T={TPI}")
            T, TPI, TCI_array, STOI_array, CI, CINC, CIND = incident(
                T, TPI, TCI_array, STOI_array, CI, CINC, AB, CIND
            )

        if T > TF:
            repeat = False

    PTOI_array, PTOP_array, PINC, PIND, PPA, PTPA, PTA, PTSP, CM = calc_final_results(
        STOI_array, STOP_array, CINC, CIND, CI, CPA, CP, CBP, CA, DP, CBI, DI, T, STA, STVP
    )

    return {
        'INTERVENTION DRONES': DI,
        'PATROL DRONES': DP,
        'SENSOR RANGE (m)': AB,
        'PATROL FREQUENCY (min)': FS,
        **{f'PTOI_{i+1}': val for i, val in enumerate(PTOI_array)},
        **{f'PTOP_{i+1}': val for i, val in enumerate(PTOP_array)},
        'PINC': PINC,
        'PIND': PIND,
        'PPA': PPA,
        'PTPA': PTPA,
        'PTA': PTA,     
        'PTSP': PTSP,   
        'CM': CM
    }

# ===================================== MAIN ====================================== #

def main():

    scenarios = {
        "actual": {
            "DP": 3,
            "DI": 1,
            "AB": 72,
            "FS": 90
        },
        "more_cover": {
            "DP": 5,
            "DI": 1,
            "AB": 138,
            "FS": 30
        },
        "better_attention": {
            "DP": 3,
            "DI": 2,
            "AB": 110,
            "FS": 50
        },
        "balanced": {
            "DP": 4,
            "DI": 2,
            "AB": 110,
            "FS": 40
        }
    }
    scenario = scenarios["actual"] 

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