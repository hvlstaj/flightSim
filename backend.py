import jsbsim
import asyncio
import websockets
import json
import math
import time
import sys

WS_HOST = "0.0.0.0"
WS_PORT = 8081
clients = set()

# Filo büyüklüğünü buradan 1 ile 10 arasında istediğin gibi değiştirebilirsin
NUM_AIRCRAFT = 5
fleet = {}

class Aircraft:
    def __init__(self, callsign, fdm):
        self.callsign = callsign
        self.fdm = fdm
        self.active_flight_mode = "AUTO_ROUTE"
        self.flight_phase = "BEKLEME"
        self.is_takeoff_authorized = False
        self.manual_inputs = {"ail": 0.0, "ele": 0.0, "thr": 0.5}
        self.route_waypoints = []
        self.rth_waypoints = []
        self.active_waypoints = []
        self.dynamic_waypoints = []
        self.current_wp_idx = 0
        self.target_manual_pitch = 0.0

def clean_val(val):
    if val is None or math.isnan(val) or math.isinf(val):
        return 0.0
    return val

def calculate_bearing(lat1, lon1, lat2, lon2):
    lat1, lat2 = math.radians(lat1), math.radians(lat2)
    dlon = math.radians(lon2 - lon1)
    x = math.sin(dlon) * math.cos(lat2)
    y = math.cos(lat1) * math.sin(lat2) - (math.sin(lat1) * math.cos(lat2) * math.cos(dlon))
    return (math.degrees(math.atan2(x, y)) + 360) % 360

def get_distance(lat1, lon1, lat2, lon2):
    R = 6371000
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlon/2)**2
    a = max(0.0, min(1.0, a))
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

def calculate_point_along_path(lat, lon, bearing, distance_m):
    R = 6371000.0
    brng = math.radians(bearing)
    lat1 = math.radians(lat)
    lon1 = math.radians(lon)
    lat2 = math.asin(math.sin(lat1) * math.cos(distance_m / R) + math.cos(lat1) * math.sin(distance_m / R) * math.cos(brng))
    lon2 = lon1 + math.atan2(math.sin(brng) * math.sin(distance_m / R) * math.cos(lat1), math.cos(distance_m / R) - math.sin(lat1) * math.sin(lat2))
    return math.degrees(lat2), math.degrees(lon2)

def yakit_doldur(fdm, yuzde):
    hedef_yakit_lbs = 7162.0 * (yuzde / 100.0)
    try:
        fdm.set_property_value('propulsion/tank[0]/contents-lbs', hedef_yakit_lbs / 2.0)
        fdm.set_property_value('propulsion/tank[1]/contents-lbs', hedef_yakit_lbs / 2.0)
        for i in range(2, 12):
            fdm.set_property_value(f'propulsion/tank[{i}]/contents-lbs', 0.0)
    except: pass

async def handle_client_message(message):
    try:
        data = json.loads(message)
        
        target_callsign = data.get("target")
        if not target_callsign or target_callsign not in fleet:
            return
            
        ac = fleet[target_callsign]

        if data["type"] == "START_TAKEOFF":
            ac.is_takeoff_authorized = True

        elif data["type"] == "MODE":
            mode = data["mode"]
            if mode == "MANUAL":
                ac.active_flight_mode = "MANUAL"
                ac.flight_phase = "MANUAL"
            elif mode == "AUTO_ROUTE":
                ac.active_flight_mode = "AUTO_ROUTE"
                ac.active_waypoints = ac.route_waypoints
                ac.current_wp_idx = 0
                ac.flight_phase = ac.active_waypoints[ac.current_wp_idx]["state"] if ac.is_takeoff_authorized else "BEKLEME"
            elif mode == "AUTO_RTH":
                ac.active_flight_mode = "AUTO_RTH"
                takeoff_wp = ac.route_waypoints[0]
                pist_acisi = calculate_bearing(takeoff_wp["lat_start"], takeoff_wp["lon_start"], takeoff_wp["lat_end"], takeoff_wp["lon_end"])
                
                app_lat, app_lon = calculate_point_along_path(takeoff_wp["lat_start"], takeoff_wp["lon_start"], (pist_acisi + 180.0) % 360.0, 10000)
                safe_alt = takeoff_wp.get("alt", 2760.0)
                app_alt = safe_alt + 3000.0 # YENİ: Approach noktası 3000 Feet yapıldı
                
                ac.rth_waypoints = [
                    {"state": "APPROACH", "lat": app_lat, "lon": app_lon, "alt": app_alt, "speed": 260},
                    {"state": "LANDING", "lat_start": takeoff_wp["lat_start"], "lon_start": takeoff_wp["lon_start"], "lat_end": takeoff_wp["lat_end"], "lon_end": takeoff_wp["lon_end"], "alt": safe_alt, "speed": 160}
                ]
                ac.active_waypoints = ac.rth_waypoints
                ac.current_wp_idx = 0
                ac.flight_phase = "APPROACH"

        elif data["type"] == "START_NEW_ROUTE":
            if len(ac.dynamic_waypoints) > 0:
                ac.active_flight_mode = "AUTO_ROUTE"
                ac.active_waypoints = list(ac.dynamic_waypoints)
                ac.current_wp_idx = 0
                ac.flight_phase = ac.active_waypoints[0]["state"]

        elif data["type"] == "CHANGE_ROUTE":
            r_id = data.get("route_id", "rota")
            try:
                with open(f'{r_id}.json', 'r') as f:
                    yeni_ham_rota = json.load(f)
                
                islenmis_rota = []
                for i, wp in enumerate(yeni_ham_rota):
                    if wp["state"] == "LANDING":
                        pist_acisi = calculate_bearing(wp["lat_start"], wp["lon_start"], wp["lat_end"], wp["lon_end"])
                        app_lat, app_lon = calculate_point_along_path(wp["lat_start"], wp["lon_start"], (pist_acisi + 180.0) % 360.0, 10000)
                        safe_alt = wp.get("alt", 2760.0)
                        app_alt = safe_alt + 3000.0 # YENİ: Approach noktası 3000 Feet yapıldı
                        islenmis_rota.append({"state": "APPROACH", "lat": app_lat, "lon": app_lon, "alt": app_alt, "speed": 260})
                    islenmis_rota.append(wp)
                
                ac.route_waypoints = islenmis_rota
                
                if ac.active_flight_mode == "AUTO_ROUTE":
                    ac.active_waypoints = ac.route_waypoints
                    ac.current_wp_idx = 0
                    ac.flight_phase = ac.active_waypoints[0]["state"]
                    print(f"🚀 {ac.callsign} GÖREV GÜNCELLENDİ: {r_id}.json rotasına yöneliyor!")
            except Exception as e:
                print(f"HATA: {r_id}.json yüklenemedi - {e}")

        elif data["type"] == "MANUAL_CTRL":
            if ac.active_flight_mode == "MANUAL":
                ac.manual_inputs["ail"] = float(data["ail"])
                ac.manual_inputs["ele"] = float(data["ele"])
                ac.manual_inputs["thr"] = float(data["thr"])
    except: pass

def otopilot_calistir(ac, current_lat, current_lon, current_alt, current_speed, current_pitch, current_roll, current_heading, wp, prev_wp_alt):
    fdm = ac.fdm
    hedef_aci_gercek = 0.0

    if ac.flight_phase == "BEKLEME":
        fdm.set_property_value('fcs/throttle-cmd-norm', 0.0)
        fdm.set_property_value('fcs/left-brake-cmd-norm', 1.0)
        fdm.set_property_value('fcs/right-brake-cmd-norm', 1.0)
        return current_heading

    elif ac.flight_phase == "TAKEOFF":
        hedef_aci_gercek = calculate_bearing(wp["lat_start"], wp["lon_start"], wp["lat_end"], wp["lon_end"])
        aci_hatasi = (hedef_aci_gercek - current_heading + 540) % 360 - 180

        hedef_yatis = max(-5.0, min(5.0, aci_hatasi * 1.5))
        fdm.set_property_value('fcs/aileron-cmd-norm', max(-1.0, min(1.0, (hedef_yatis - current_roll) * 0.1)))
        fdm.set_property_value('fcs/throttle-cmd-norm', 1.0)
        if current_speed > 140:
            hedef_yunuslama = 15.0
            fdm.set_property_value('fcs/elevator-cmd-norm', max(-1.0, min(1.0, (hedef_yunuslama - current_pitch) * -0.2)))
        else:
            fdm.set_property_value('fcs/elevator-cmd-norm', 0.0)

    elif ac.flight_phase in ["CRUISE", "APPROACH", "ORBIT"]:
        hedef_lat = wp.get("lat", wp.get("lat_start", current_lat))
        hedef_lon = wp.get("lon", wp.get("lon_start", current_lon))
        bearing_to_target = calculate_bearing(current_lat, current_lon, hedef_lat, hedef_lon)
        dist_to_target = get_distance(current_lat, current_lon, hedef_lat, hedef_lon)

        if ac.flight_phase == "ORBIT":
            user_radius = wp.get("radius", 2500.0)
            
            if not wp.get("center_captured", False):
                if dist_to_target > 2000.0: 
                    hedef_aci_gercek = bearing_to_target
                    hedef_hiz = wp.get("speed", 400.0) 
                else:
                    wp["center_captured"] = True
            
            if wp.get("center_captured", False):
                virtual_orbit_radius = max(200.0, user_radius - 300.0)
                target_bearing = (bearing_to_target + 90.0) % 360
                radius_error = dist_to_target - virtual_orbit_radius
                
                ideal_speed_ms = math.sqrt(user_radius * 9.81)
                ideal_speed_kts = ideal_speed_ms * 1.94384

                if abs(radius_error) < 50.0:
                    correction_angle = 0.0
                    hedef_hiz = ideal_speed_kts
                elif radius_error < 0:
                    correction_angle = 0.0
                    hiz_ekle = min(40.0, abs(radius_error) * 0.2)
                    hedef_hiz = ideal_speed_kts + hiz_ekle
                else:
                    correction_angle = min(25.0, radius_error * 0.04)
                    hiz_kes = min(20.0, radius_error * 0.1)
                    hedef_hiz = ideal_speed_kts - hiz_kes

                hedef_aci_gercek = (target_bearing - correction_angle) % 360
                hedef_hiz = max(220.0, min(450.0, hedef_hiz))

        else:
            hedef_aci_gercek = bearing_to_target
            hedef_hiz = wp.get("speed", 400.0)

        if ac.flight_phase in ["CRUISE", "ORBIT"]:
            fdm.set_property_value('gear/gear-cmd-norm', 0.0)
            fdm.set_property_value('fcs/flap-cmd-norm', 0.0)
        elif ac.flight_phase == "APPROACH":
            fdm.set_property_value('gear/gear-cmd-norm', 0.0)
            fdm.set_property_value('fcs/flap-cmd-norm', 0.5)

        try:
            aci_hatasi = (hedef_aci_gercek - current_heading + 540) % 360 - 180
            error_weight = min(1.0, abs(aci_hatasi) / 10.0)
            hedef_yatis = max(-75.0, min(75.0, aci_hatasi * (1.5 + error_weight * 3.0)))
            yatis_hatasi = hedef_yatis - current_roll

            hiz_carpani = 300.0 / max(300.0, current_speed)
            dinamik_aileron_kazanci = (0.01 + math.pow(min(1.0, abs(yatis_hatasi) / 30.0), 1.5) * 0.15) * hiz_carpani
            fdm.set_property_value('fcs/aileron-cmd-norm', max(-1.0, min(1.0, yatis_hatasi * dinamik_aileron_kazanci)))

            irtifa_hatasi = wp.get("alt", current_alt) - current_alt
            roll_comp_power = math.pow(abs(current_roll) / 60.0, 3) * 0.70
            min_pitch_limit = -25.0 if ac.flight_phase == "CRUISE" else -15.0
            hedef_yunuslama = max(min_pitch_limit, min(15.0, irtifa_hatasi * 0.02)) + roll_comp_power

            pitch_hatasi = hedef_yunuslama - current_pitch
            dinamik_elevator_kazanci = 0.02 + (min(1.0, abs(pitch_hatasi) / 5.0) * 0.30)
            fdm.set_property_value('fcs/elevator-cmd-norm', max(-1.0, min(1.0, pitch_hatasi * -dinamik_elevator_kazanci)))

            hiz_hatasi = hedef_hiz - current_speed
            guncel_gaz = fdm.get_property_value('fcs/throttle-cmd-norm')

            if hiz_hatasi < -10.0:
                fdm.set_property_value('fcs/throttle-cmd-norm', 0.0)
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 1.0)
            elif hiz_hatasi < -2.0:
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 0.0)
                fdm.set_property_value('fcs/throttle-cmd-norm', max(0.0, guncel_gaz - 0.02))
            elif hiz_hatasi > 5.0:
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 0.0)
                fdm.set_property_value('fcs/throttle-cmd-norm', min(1.0, guncel_gaz + 0.01))
            else:
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 0.0)
                fdm.set_property_value('fcs/throttle-cmd-norm', max(0.0, min(1.0, guncel_gaz + (hiz_hatasi * 0.001))))

            if irtifa_hatasi < -500 and current_pitch < -10.0:
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 1.0)
                fdm.set_property_value('fcs/throttle-cmd-norm', 0.0)
        except: pass

    elif ac.flight_phase == "LANDING":
        fdm.set_property_value('gear/gear-cmd-norm', 1.0)
        fdm.set_property_value('fcs/flap-cmd-norm', 1.0)

        pist_acisi = calculate_bearing(wp["lat_start"], wp["lon_start"], wp["lat_end"], wp["lon_end"])
        td_lat, td_lon = calculate_point_along_path(wp["lat_start"], wp["lon_start"], pist_acisi, 300)
        dist_to_td = get_distance(current_lat, current_lon, td_lat, td_lon)
        brng_to_td = calculate_bearing(current_lat, current_lon, td_lat, td_lon)

        angle_diff = (pist_acisi - brng_to_td + 540) % 360 - 180
        xte_meters = math.sin(math.radians(angle_diff)) * dist_to_td

        lookahead_dist = max(2500.0, dist_to_td * 0.3)
        intercept_angle = math.degrees(math.atan2(-xte_meters, lookahead_dist))
        max_intercept = 45.0 if dist_to_td > 3000 else (20.0 if dist_to_td > 1000 else 5.0)
        intercept_angle = max(-max_intercept, min(max_intercept, intercept_angle))
        hedef_aci_gercek = (pist_acisi + intercept_angle + 360) % 360
        aci_hatasi = (hedef_aci_gercek - current_heading + 540) % 360 - 180

        error_weight = min(1.0, abs(aci_hatasi) / 10.0)
        max_yatis_landing = 60.0 if dist_to_td > 4000 else (35.0 if dist_to_td > 1500 else 15.0)
        hedef_yatis = max(-max_yatis_landing, min(max_yatis_landing, aci_hatasi * (1.5 + error_weight * 3.0)))
        
        yatis_hatasi = hedef_yatis - current_roll
        hiz_carpani = 300.0 / max(300.0, current_speed)
        dinamik_aileron_kazanci = (0.01 + math.pow(min(1.0, abs(yatis_hatasi) / 30.0), 1.5) * 0.15) * hiz_carpani
        aileron_limit = 0.80 if dist_to_td > 2500 else 0.40
        fdm.set_property_value('fcs/aileron-cmd-norm', max(-aileron_limit, min(aileron_limit, yatis_hatasi * dinamik_aileron_kazanci)))

        if dist_to_td < 2500:
            fdm.set_property_value('fcs/rudder-cmd-norm', max(-0.5, min(0.5, aci_hatasi * 0.02)))
        else:
            fdm.set_property_value('fcs/rudder-cmd-norm', 0.0)

        pist_rakimi = wp.get("alt", 2760.0)
        
        # --- YENİ GLIDESLOPE MATEMATİĞİ (3000 FEET RAMPA) ---
        ramp_orani = max(0.0, min(1.0, dist_to_td / 10000.0))
        hedef_alt = pist_rakimi + (ramp_orani * 3000.0) # 10 km'den 3000 feet ile dümdüz bir süzülüş

        irtifa_hatasi = hedef_alt - current_alt
        alt_agl = current_alt - pist_rakimi
        
        any_wow = (fdm.get_property_value('gear/unit[0]/WOW') > 0 or fdm.get_property_value('gear/unit[1]/WOW') > 0 or fdm.get_property_value('gear/unit[2]/WOW') > 0)

        # HIZ YÖNETİMİ (Gaz Kesme ve Hava Freni)
        if alt_agl < 120.0:
            hedef_hiz = 0.0 
        else:
            hedef_hiz = 200.0 if dist_to_td > 5000 else (160.0 if dist_to_td > 2000 else wp.get("speed", 140.0))

        if any_wow:
            hedef_yunuslama = -1.5 # Teker değdiğinde zıplamayı önlemek için burnu yere ez
            fdm.set_property_value('fcs/throttle-cmd-norm', 0.0)
            fdm.set_property_value('fcs/left-brake-cmd-norm', 1.0)
            fdm.set_property_value('fcs/right-brake-cmd-norm', 1.0)
            fdm.set_property_value('fcs/speedbrake-cmd-norm', 1.0)
            
            pitch_hatasi = hedef_yunuslama - current_pitch
            fdm.set_property_value('fcs/elevator-cmd-norm', max(-1.0, min(1.0, pitch_hatasi * -0.1)))
        else:
            roll_comp_power = math.pow(abs(current_roll) / 50.0, 2) * 0.30
            
            # --- YENİ KADEMELİ FLARE SİSTEMİ (SON SANİYE DALIŞI İPTALİ) ---
            if alt_agl < 100.0:
                # 100 feet'in (30 metre) altında otopilot ÇİZGİYİ (irtifa_hatasını) DİNLENMEZ.
                # Sadece yere olan yakınlığına göre burnunu yavaşça kaldırarak paraşüt gibi süzülür.
                oran = max(0.0, min(1.0, 1.0 - (alt_agl / 100.0)))
                hedef_yunuslama = (-3.0 * (1.0 - oran)) + (5.0 * oran) # -3 dereceden yavaşça +5 dereceye çık
            else:
                hedef_yunuslama = max(-10.0, min(10.0, irtifa_hatasi * 0.06)) + roll_comp_power
                
            pitch_hatasi = hedef_yunuslama - current_pitch
            dinamik_elevator_kazanci = 0.02 + (min(1.0, abs(pitch_hatasi) / 5.0) * 0.25)
            fdm.set_property_value('fcs/elevator-cmd-norm', max(-1.0, min(1.0, pitch_hatasi * -dinamik_elevator_kazanci)))

            # Hız ve Hava Freni Yönetimi
            hiz_hatasi = hedef_hiz - current_speed
            guncel_gaz = fdm.get_property_value('fcs/throttle-cmd-norm')

            if hiz_hatasi < -5.0 or (dist_to_td < 8000 and current_speed > 210):
                fdm.set_property_value('fcs/throttle-cmd-norm', 0.0)
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 1.0)
            elif hiz_hatasi > 5.0:
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 0.0)
                fdm.set_property_value('fcs/throttle-cmd-norm', min(1.0, guncel_gaz + 0.02))
            else:
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 0.0)
                fdm.set_property_value('fcs/throttle-cmd-norm', max(0.0, min(1.0, guncel_gaz + (hiz_hatasi * 0.005))))

    return hedef_aci_gercek

async def terminal_input_loop():
    loop = asyncio.get_running_loop()
    print("\n-----------------------------------------------------------")
    print("🚀 FİLO KOMUT MERKEZİ BAŞLATILDI!")
    print("📍 DİNAMİK ROTA (Terminalden BİREYSEL hedef atama)")
    print("   ZORUNLU 6 DEĞER: Uçak_Kodu, Enlem, Boylam, İrtifa(FT), Seyir_Hızı(KTS), Yarıçap(M)")
    print("   Örnek:  Viper-2, 40.1234, 32.5678, 10000, 450, 2000")
    print("-----------------------------------------------------------\n")

    while True:
        try:
            line = await loop.run_in_executor(None, sys.stdin.readline)
            line = line.strip()
            if not line: continue

            parts = [p.strip() for p in line.split(',')]
            if len(parts) >= 6:
                target_callsign = parts[0]
                try:
                    lat = float(parts[1])
                    lon = float(parts[2])
                    alt = float(parts[3])
                    speed = float(parts[4])
                    radius = float(parts[5])
                except ValueError:
                    print("❌ Hata: İrtifa, Hız ve Yarıçap sayısal değer olmalıdır.")
                    continue

                if target_callsign not in fleet:
                    print(f"❌ Hata: '{target_callsign}' adında bir uçak bulunamadı. Mevcut uçaklar: {', '.join(fleet.keys())}")
                    continue

                new_wp = {
                    "state": "CRUISE",
                    "lat": lat,
                    "lon": lon,
                    "alt": alt,
                    "speed": speed,
                    "radius": radius
                }
                
                ac = fleet[target_callsign]
                ac.dynamic_waypoints.clear()
                ac.dynamic_waypoints.append(new_wp)
                
                if ac.active_flight_mode == "AUTO_ROUTE" and ac.active_waypoints == ac.dynamic_waypoints:
                    ac.current_wp_idx = 0
                    ac.flight_phase = "CRUISE"
                
                print(f"✅ BİREYSEL EMİR: {target_callsign} için hedef alındı! Hız: {speed} Kts, Yarıçap: {radius} Metre.")
                
                payload = json.dumps({"type": "NEW_WAYPOINT", "target": target_callsign, "wp": new_wp})
                for c in list(clients):
                    asyncio.create_task(c.send(payload))
            else:
                print("❌ Hata: 6 değer girmelisiniz (Uçak_Kodu, Enlem, Boylam, İrtifa, Hız, Yarıçap).")
        except Exception as e: 
            print(f"❌ Komut Hatası: {e}")

async def flight_loop():
    try:
        with open('rota.json', 'r') as f:
            raw_waypoints = json.load(f)
    except Exception as e:
        print(f"Uyarı: rota.json yüklenirken hata oluştu: {e}")
        return

    base_route = []
    for i, wp in enumerate(raw_waypoints):
        if wp["state"] == "LANDING":
            pist_acisi = calculate_bearing(wp["lat_start"], wp["lon_start"], wp["lat_end"], wp["lon_end"])
            app_lat, app_lon = calculate_point_along_path(wp["lat_start"], wp["lon_start"], (pist_acisi + 180.0) % 360.0, 10000)
            safe_alt = wp.get("alt", 2760.0)
            app_alt = safe_alt + 3000.0 # YENİ: Approach noktası 3000 Feet yapıldı
            base_route.append({"state": "APPROACH", "lat": app_lat, "lon": app_lon, "alt": app_alt, "speed": 260})
        base_route.append(wp)

    for i in range(1, NUM_AIRCRAFT + 1):
        callsign = f"Viper-{i}"
        fdm = jsbsim.FGFDMExec('jsbsim')
        fdm.load_model('f16')
        
        ac = Aircraft(callsign, fdm)
        ac.route_waypoints = list(base_route)
        ac.active_waypoints = ac.route_waypoints
        fleet[callsign] = ac

        ilk_nokta = ac.active_waypoints[0] if ac.active_waypoints else None
        if ilk_nokta and ilk_nokta["state"] == "TAKEOFF":
            pist_acisi = calculate_bearing(ilk_nokta["lat_start"], ilk_nokta["lon_start"], ilk_nokta["lat_end"], ilk_nokta["lon_end"])
            
            offset_meters = 60.0 * (i - 1)
            start_lat, start_lon = calculate_point_along_path(ilk_nokta["lat_start"], ilk_nokta["lon_start"], (pist_acisi + 180.0) % 360.0, offset_meters)

            fdm.set_property_value('ic/lat-gc-deg', start_lat)
            fdm.set_property_value('ic/long-gc-deg', start_lon)
            
            safe_tk_alt = ilk_nokta.get("alt", 2760.0)
            fdm.set_property_value('ic/terrain-elevation-ft', safe_tk_alt)
            fdm.set_property_value('ic/h-sl-ft', safe_tk_alt + 5.58)
            fdm.set_property_value('ic/psi-true-deg', pist_acisi)
            fdm.set_property_value('ic/vc-kts', 0)
            fdm.set_property_value('gear/gear-cmd-norm', 1.0)

        fdm.run_ic()
        fdm.set_property_value('propulsion/engine/set-running', 1)

        for j in range(12):
            try: fdm.set_property_value(f'inertia/pointmass-weight-lbs[{j}]', 0.0)
            except: pass

        yakit_doldur(fdm, 100.0)

    start_time = time.time()

    while True:
        current_wall_time = time.time() - start_time
        fleet_telemetry = []

        for callsign, ac in fleet.items():
            fdm = ac.fdm
            
            while fdm.get_property_value('simulation/sim-time-sec') < current_wall_time:
                fdm.run()
                if math.isnan(fdm.get_property_value('position/lat-gc-deg')): break

            c_lat = fdm.get_property_value('position/lat-gc-deg')
            if math.isnan(c_lat): 
                continue

            c_lon = fdm.get_property_value('position/long-gc-deg')
            c_alt = fdm.get_property_value('position/h-sl-ft')
            c_agl = fdm.get_property_value('position/h-agl-ft')
            c_hdg = fdm.get_property_value('attitude/psi-deg')
            c_pch = fdm.get_property_value('attitude/theta-deg')
            c_rol = fdm.get_property_value('attitude/phi-deg')
            c_spd = fdm.get_property_value('velocities/vc-kts')
            c_thrust = fdm.get_property_value('propulsion/engine[0]/thrust-lbs')
            c_rpm = fdm.get_property_value('propulsion/engine[0]/n2')
            c_thr_cmd = fdm.get_property_value('fcs/throttle-cmd-norm')
            c_g_load = fdm.get_property_value('accelerations/n-z-cg-fps_sec') / -32.174
            sim_time = fdm.get_property_value('simulation/sim-time-sec')
            c_fuel = fdm.get_property_value('propulsion/total-fuel-lbs')

            dist_disp = 0.0
            hedef_hdg_disp = c_hdg
            wp = None

            if ac.active_flight_mode != "MANUAL":
                ac.target_manual_pitch = c_pch

                if ac.current_wp_idx < len(ac.active_waypoints):
                    wp = ac.active_waypoints[ac.current_wp_idx]

                    hedef_lat_mesafe = wp.get("lat", wp.get("lat_start", c_lat))
                    hedef_lon_mesafe = wp.get("lon", wp.get("lon_start", c_lon))
                    dist_disp = get_distance(c_lat, c_lon, hedef_lat_mesafe, hedef_lon_mesafe)

                    if ac.flight_phase == "BEKLEME" and ac.is_takeoff_authorized:
                        ac.flight_phase = "TAKEOFF"
                        fdm.set_property_value('fcs/left-brake-cmd-norm', 0.0)
                        fdm.set_property_value('fcs/right-brake-cmd-norm', 0.0)

                    if ac.flight_phase == "TAKEOFF" and c_alt > wp.get("alt", 2760.0) + 400:
                        ac.current_wp_idx += 1
                        if ac.current_wp_idx < len(ac.active_waypoints):
                            wp = ac.active_waypoints[ac.current_wp_idx]
                            ac.flight_phase = wp["state"]
                    elif (ac.flight_phase == "CRUISE" or ac.flight_phase == "APPROACH") and dist_disp < 3000:
                        ac.current_wp_idx += 1
                        if ac.current_wp_idx < len(ac.active_waypoints):
                            wp = ac.active_waypoints[ac.current_wp_idx]
                            ac.flight_phase = wp["state"]
                        else:
                            ac.current_wp_idx -= 1
                            if ac.active_waypoints == ac.dynamic_waypoints:
                                ac.flight_phase = "ORBIT"
                    elif wp.get("state") == "LANDING":
                        ac.flight_phase = "LANDING"

                    prev_alt = ac.active_waypoints[ac.current_wp_idx - 1].get("alt", 4000.0) if ac.current_wp_idx > 0 else 4000.0
                    hedef_hdg_disp = otopilot_calistir(ac, c_lat, c_lon, c_alt, c_spd, c_pch, c_rol, c_hdg, wp, prev_alt)

            else:
                fdm.set_property_value('fcs/aileron-cmd-norm', ac.manual_inputs["ail"])
                fdm.set_property_value('fcs/throttle-cmd-norm', ac.manual_inputs["thr"])
                fdm.set_property_value('fcs/speedbrake-cmd-norm', 0.0)
                fdm.set_property_value('fcs/flap-cmd-norm', 0.0)

                if abs(ac.manual_inputs["ele"]) > 0.01:
                    fdm.set_property_value('fcs/elevator-cmd-norm', ac.manual_inputs["ele"])
                    ac.target_manual_pitch = c_pch
                else:
                    pitch_hatasi = ac.target_manual_pitch - c_pch
                    fdm.set_property_value('fcs/elevator-cmd-norm', max(-1.0, min(1.0, pitch_hatasi * -0.1)))

                target_wp_name = "MANUAL KONTROL"
                display_mode = "MANUAL"

            if ac.active_flight_mode != "MANUAL":
                if ac.active_flight_mode == "AUTO_RTH":
                    target_wp_name = "EVE DÖNÜŞ (RTH)"
                elif ac.active_waypoints == ac.dynamic_waypoints:
                    target_wp_name = f"D-WP ({ac.flight_phase})" if wp else "BİTTİ"
                else:
                    target_wp_name = f"WP-{ac.current_wp_idx+1} ({wp.get('state', '')})" if wp else "BİTTİ"
                display_mode = f"AUTO ({ac.flight_phase})"

            any_wow = (fdm.get_property_value('gear/unit[0]/WOW') > 0 or fdm.get_property_value('gear/unit[1]/WOW') > 0 or fdm.get_property_value('gear/unit[2]/WOW') > 0)
            is_stopped = (ac.flight_phase == "LANDING" and any_wow and c_spd < 1.0)

            if (sim_time >= 2.0) and not is_stopped:
                telemetry_data = {
                    "time": clean_val(sim_time), "lat": clean_val(c_lat), "lon": clean_val(c_lon), 
                    "alt": clean_val(c_alt), "agl": clean_val(c_agl),
                    "rol": clean_val(c_rol), "pch": clean_val(c_pch), "hdg": clean_val(c_hdg), 
                    "spd": clean_val(c_spd), "thrust": clean_val(c_thrust), "rpm": clean_val(c_rpm),
                    "thr_cmd": clean_val(c_thr_cmd), 
                    "g_load": clean_val(c_g_load), "dist": clean_val(dist_disp),
                    "target_hdg": clean_val(hedef_hdg_disp), "fuel": clean_val(c_fuel),
                    "target_wp": target_wp_name, "mode": display_mode, 
                    "flight_mode": ac.active_flight_mode, "callsign": ac.callsign, 
                    "phase": ac.flight_phase, "is_stopped": is_stopped
                }
                fleet_telemetry.append(telemetry_data)

        if clients and fleet_telemetry:
            payload = json.dumps({
                "type": "FLEET_TELEMETRY",
                "fleet": fleet_telemetry
            })
            for client in list(clients):
                try:
                    await client.send(payload)
                except: pass

        await asyncio.sleep(0.02)

async def ws_handler(websocket):
    clients.add(websocket)
    try:
        async for message in websocket:
            await handle_client_message(message)
    except: pass
    finally: clients.remove(websocket)

async def main():
    await asyncio.gather(websockets.serve(ws_handler, WS_HOST, WS_PORT), flight_loop(), terminal_input_loop())

if __name__ == "__main__":
    asyncio.run(main())
