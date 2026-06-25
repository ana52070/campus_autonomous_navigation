from pyproj import CRS, Transformer
import threading
import serial
import time
import math
import io


def crc_table():
    table = []
    for i in range(256):
        crc = i
        for j in range(8, 0, -1):
            if crc & 1:
                crc = (crc >> 1) ^ 0xEDB88320
            else:
                crc >>= 1
        table.append(crc)
    return table

NMEA_EXPEND_CRC_TABLE = crc_table()


def nmea_expend_crc(nmea_expend_sentence):
    def calculate_crc32(data):
        crc = 0
        for byte in data:
            crc = NMEA_EXPEND_CRC_TABLE[(crc ^ byte) & 0xFF] ^ (crc >> 8)
        return crc & 0xFFFFFFFF

    try:
        sentence, crc = nmea_expend_sentence[1:].split("*")
        crc = crc[:8]
    except:
        return False
    calculated_crc = calculate_crc32(sentence.encode())
    return crc.lower() == format(calculated_crc, '08x')

def nmea_crc(nmea_sentence):
    try:
        sentence, crc = nmea_sentence[1:].split("*")
        crc = crc[:2]
    except:
        return False
    calculated_checksum = 0
    for char in sentence:
        calculated_checksum ^= ord(char)
    calculated_checksum_hex = format(calculated_checksum, 'X')
    return calculated_checksum_hex.zfill(2) == crc.upper()

def msg_seperate(msg:str):
    return msg[1:msg.find('*')].split(',')

def PVTSLN_solver(msg:str):
    parts = msg_seperate(msg)
    bestpos_hgt    = float(parts[3+7])
    bestpos_lat    = float(parts[4+7])
    bestpos_lon    = float(parts[5+7])
    bestpos_hgtstd = float(parts[6+7])
    bestpos_latstd = float(parts[7+7])
    bestpos_lonstd = float(parts[8+7])
    fix = (bestpos_hgt, bestpos_lat, bestpos_lon, bestpos_hgtstd, bestpos_latstd, bestpos_lonstd)
    return fix


def GNHPR_solver(msg:str):
    parts = msg_seperate(msg)
    heading = float(parts[3-1])
    pitch   = float(parts[4-1])
    roll    = float(parts[5-1])
    quality = int(parts[6-1])
    orientation = (heading, pitch, roll, quality)
    return orientation


def BESTNAV_solver(msg:str):
    parts = msg_seperate(msg)
    vel_hor_std = float(parts[-1])
    vel_ver_std = float(parts[-2])
    vel_ver     = float(parts[-3])
    vel_heading = float(parts[-4])
    vel_hor     = float(parts[-5])
    vel_north   = vel_hor * math.cos(math.radians(vel_heading))
    vel_east    = vel_hor * math.sin(math.radians(vel_heading))
    return (vel_east, vel_north, vel_ver, vel_hor_std, vel_hor_std, vel_ver_std)


def create_utm_trans(lat, lon):
    zone_number            = int((lon + 180) / 6) + 1
    isnorth                = lat >= 0
    wgs84_crs              = CRS("epsg:4326")
    utm_crs_str            = f"epsg:326{zone_number}" if isnorth else f"epsg:327{zone_number}"
    utm_crs                = CRS(utm_crs_str)
    transformer            = Transformer.from_crs(wgs84_crs, utm_crs, always_xy=True)
    return transformer


def utm_trans(transformer, lon, lat):
    utm_x, utm_y           = transformer.transform(lon, lat)
    return (utm_x, utm_y)


class UM982Serial(threading.Thread):
    def __init__(self, port, band):
        super().__init__(daemon=True)
        # Open serial port
        self.ser            = serial.Serial(port, band, timeout=1.0)
        # ===== 关键优化：用 BufferedReader 包装串口 =====
        # pyserial 的 readline() 内部是 read(1) 逐字节循环，每字节一次 syscall
        # BufferedReader 会批量从内核读取（默认 4096 字节），再在用户空间缓冲分行
        # 这样 syscall 次数从每秒上万次降到每秒几次
        self.reader         = io.BufferedReader(self.ser, buffer_size=4096)

        # Set running flag
        self.isRUN          = True
        # Data
        self.fix            = None
        self.orientation    = None
        self.vel            = None
        self.utmpos         = None
        self._fix_updated   = False
        # Read initial data
        self._wait_first_fix()
        # wgs84 to utm
        bestpos_hgt, bestpos_lat, bestpos_lon, bestpos_hgtstd, bestpos_latstd, bestpos_lonstd = self.fix
        self.transformer = create_utm_trans(bestpos_lat, bestpos_lon)
        self.utmpos      = utm_trans(self.transformer, bestpos_lon, bestpos_lat)

    def _wait_first_fix(self, max_attempts=100):
        """等待第一帧有效的 PVTSLNA 数据"""
        for i in range(max_attempts):
            self.read_frame()
            if self.fix is not None:
                return
        raise RuntimeError("UM982: 未能在启动阶段获取到有效的 PVTSLNA 定位数据")

    def stop(self):
        self.isRUN = False
        time.sleep(0.2)
        try:
            self.reader.close()
        except:
            pass
        if self.ser.is_open:
            self.ser.close()

    def read_frame(self):
        try:
            raw = self.reader.readline()
            if not raw:
                return
            frame = raw.decode('utf-8', errors='ignore').strip()
            if not frame:
                return
        except (serial.SerialException, OSError, ValueError):
            return

        if frame.startswith("#PVTSLNA") and nmea_expend_crc(frame):
            self.fix = PVTSLN_solver(frame)
            self._fix_updated = True
        elif frame.startswith("$GNHPR") and nmea_crc(frame):
            self.orientation = GNHPR_solver(frame)
        elif frame.startswith("#BESTNAVA") and nmea_expend_crc(frame):
            self.vel = BESTNAV_solver(frame)

    def run(self):
        while self.isRUN:
            self.read_frame()
            if self._fix_updated and self.fix is not None:
                self._fix_updated = False
                bestpos_hgt, bestpos_lat, bestpos_lon, bestpos_hgtstd, bestpos_latstd, bestpos_lonstd = self.fix
                self.utmpos = utm_trans(self.transformer, bestpos_lon, bestpos_lat)


if __name__ == "__main__":
    um982 = UM982Serial("/dev/rtk1", 921600)
    um982.start()