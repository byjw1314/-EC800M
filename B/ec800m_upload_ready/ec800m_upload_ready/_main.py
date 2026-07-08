"""
鎻愰珮 CPU 涓婚: AT+LOG=17,5
"""
import utime
from machine import ExtInt, Pin, UART
from umqtt import MQTTClient
from usr.protocol import WebSocketClient
from usr.utils import ChargeManager, AudioManager, NetManager, TaskManager
from usr.threading import Thread, Event, Condition
from usr.logging import getLogger
import ujson as json


logger = getLogger(__name__)

APP_VERSION = "B-20260707-session-route-v4"
STM32_UART_ID = UART.UART2
STM32_UART_BAUD = 115200
OBSTACLE_ALERT_MIN_INTERVAL_MS = 5000
OBSTACLE_ALERT_PLAY_MS = 10000
OBSTACLE_LOCAL_TTS_ENABLED = True
OBSTACLE_LOCAL_TTS_DEVICE = 0
OBSTACLE_LOCAL_TTS_PRIORITY = 4
OBSTACLE_LOCAL_TTS_BREAKIN = 0
OBSTACLE_LOCAL_TTS_MODE_UTF8 = 2
OBSTACLE_LOCAL_TTS_VOLUME = 7
OBSTACLE_LOCAL_TTS_SPEED = 9
STARTUP_BROADCAST_ENABLED = False
STARTUP_BROADCAST_DELAY_MS = 5000
STARTUP_LIGHT_STRIP_ENABLED = False
STARTUP_LIGHT_STRIP_HOUR = 19
STARTUP_LIGHT_STRIP_SIGNAL = "BOOT_TIME_OK,LED_ON\n"
STARTUP_TIME_SYNC_TIMEOUT_SEC = 120
STARTUP_TIMEZONE = 8
STARTUP_NTP_HOST = "ntp.aliyun.com"
VOICE_WAKEUP_ENABLED = False
XIAOZHI_ENABLED = True
XIAOZHI_TEXT_INPUT_ENABLED = True
NETWORK_MANAGER_ENABLED = True
MQTT_POSITION_UPLOAD_ENABLED = True

MQTT_HOST = "u6106166.ala.cn-hangzhou.emqxsl.cn"
MQTT_PORT = 8883
MQTT_USER = "ec800m"
MQTT_PASS = "Ec800m@2026"
MQTT_CLIENT_ID = "ec800m_position_001"
MQTT_TOPIC = "game/ec800m_001/position"

OBSTACLE_PREFIXES = ("OBS", "OBSTACLE", "WARN", "WARNING", "ALERT")
OBSTACLE_JSON_TYPES = ("obstacle", "obs", "warning", "warn", "alert")
OBSTACLE_DISTANCE_KEYS = ("distance", "distance_m", "obstacle", "obstacle_m", "dist")
SAFETY_MODULE_SUPPRESS_MS = 5000
LOCAL_TTS_POST_PLAY_SLEEP_MS = 200
SAFETY_ALERT_TYPES = (
    "OBSTACLE",
    "STEP_DOWN",
    "STEP_UP",
    "TURN_LEFT",
    "TURN_RIGHT",
    "STOP",
    "FALL",
)
SAFETY_EVENT_ALIASES = {
    "OBS": "OBSTACLE",
    "OBSTACLE": "OBSTACLE",
    "WARN": "OBSTACLE",
    "WARNING": "OBSTACLE",
    "ALERT": "OBSTACLE",
    "TUQI": "STEP_UP",
    "BUMP": "STEP_UP",
    "STEP_UP": "STEP_UP",
    "UP_STEP": "STEP_UP",
    "AOXIAN": "STEP_DOWN",
    "PIT": "STEP_DOWN",
    "HOLE": "STEP_DOWN",
    "STEP_DOWN": "STEP_DOWN",
    "DOWN_STEP": "STEP_DOWN",
    "LEFT": "TURN_LEFT",
    "TURN_LEFT": "TURN_LEFT",
    "RIGHT": "TURN_RIGHT",
    "TURN_RIGHT": "TURN_RIGHT",
    "STOP": "STOP",
    "FALL": "FALL",
    "NORMAL": "NORMAL",
}
SAFETY_EVENT_JSON_TYPES = (
    "obstacle",
    "obs",
    "warning",
    "warn",
    "alert",
    "tuqi",
    "aoxian",
    "step_up",
    "step_down",
    "turn_left",
    "turn_right",
    "stop",
    "fall",
    "normal",
)
SAFETY_EVENT_VALUE_KEYS = (
    "value",
    "distance",
    "distance_m",
    "obstacle",
    "obstacle_m",
    "diff",
    "diff_m",
    "height",
    "height_m",
    "depth",
    "depth_m",
)
XIAOZHI_COMMAND_PREFIXES = ("CMD", "COMMAND", "XIAOZHI", "AI", "SAY")
XIAOZHI_COMMAND_JSON_TYPES = ("cmd", "command", "xiaozhi", "ai", "say")
XIAOZHI_COMMAND_TEXT_KEYS = ("text", "cmd", "command", "prompt")


def _utf8(data):
    return data.decode()


def _float_from_text(text):
    started = False
    number = ""
    for ch in text:
        if ("0" <= ch <= "9") or ch == ".":
            number += ch
            started = True
        elif started:
            break
    if not number:
        return None
    try:
        return float(number)
    except Exception:
        return None


def _extract_obstacle_distance(line):
    line = line.strip()
    if not line:
        return None

    if line.startswith("{"):
        try:
            data = json.loads(line)
            msg_type = str(data.get("type", "")).lower()
            has_obstacle_type = msg_type in OBSTACLE_JSON_TYPES
            for key in OBSTACLE_DISTANCE_KEYS:
                if key in data:
                    if has_obstacle_type or key.startswith("obstacle") or key.startswith("distance"):
                        return float(data.get(key))
        except Exception:
            return None

    parts = line.split(",")
    if len(parts) >= 2 and parts[0].strip().upper() in OBSTACLE_PREFIXES:
        return _float_from_text(parts[1])

    lower_line = line.lower()
    obstacle_word = _utf8(b"\xe9\x9a\x9c\xe7\xa2\x8d")
    if "m" in lower_line and (obstacle_word in line or "obstacle" in lower_line):
        return _float_from_text(line)
    return None


def _distance_to_cm(value, unit):
    if value is None:
        return None
    if unit == "cm":
        return value
    if unit == "mm":
        return value / 10.0
    return value * 100.0


def _extract_value_and_unit(text):
    value = _float_from_text(text)
    lower_text = str(text or "").lower()
    if "cm" in lower_text:
        unit = "cm"
    elif "mm" in lower_text:
        unit = "mm"
    elif "m" in lower_text:
        unit = "m"
    else:
        unit = None
    return value, unit


def _build_obstacle_prompt(distance_value, unit=None):
    distance_cm = _distance_to_cm(distance_value, unit)
    if distance_cm is None:
        return _utf8(b"\xe5\x89\x8d\xe6\x96\xb9\xe6\x9c\x89\xe9\x9a\x9c\xe7\xa2\x8d\xe7\x89\xa9\xef\xbc\x8c\xe8\xaf\xb7\xe6\xb3\xa8\xe6\x84\x8f\xe9\x81\xbf\xe8\xae\xa9")
    distance_cm_int = int(distance_cm + 0.5)
    if distance_cm_int <= 0:
        return _utf8(b"\xe5\x89\x8d\xe6\x96\xb9\xe6\x9c\x89\xe9\x9a\x9c\xe7\xa2\x8d\xe7\x89\xa9\xef\xbc\x8c\xe8\xaf\xb7\xe6\xb3\xa8\xe6\x84\x8f\xe9\x81\xbf\xe8\xae\xa9")
    return (
        _utf8(b"\xe5\x89\x8d\xe6\x96\xb9\xe6\x9c\x89\xe9\x9a\x9c\xe7\xa2\x8d\xe7\x89\xa9\xef\xbc\x8c\xe8\xb7\x9d\xe7\xa6\xbb\xe7\xba\xa6")
        + str(distance_cm_int)
        + _utf8(b"\xe5\x8e\x98\xe7\xb1\xb3\xef\xbc\x8c\xe8\xaf\xb7\xe5\x87\x8f\xe9\x80\x9f\xe5\xb9\xb6\xe9\x81\xbf\xe8\xae\xa9")
    )


def _normalize_safety_event_type(raw_type):
    event_type = str(raw_type or "").strip().upper()
    event_type = event_type.replace("-", "_").replace(" ", "_")
    return SAFETY_EVENT_ALIASES.get(event_type)


def _extract_safety_value(data):
    for key in SAFETY_EVENT_VALUE_KEYS:
        if key in data:
            try:
                return float(data.get(key))
            except Exception:
                return None
    return None


def _extract_safety_value_unit(data):
    for key in SAFETY_EVENT_VALUE_KEYS:
        if key in data:
            try:
                value = float(data.get(key))
            except Exception:
                return None, None
            lower_key = str(key).lower()
            if lower_key.endswith("_cm"):
                return value, "cm"
            if lower_key.endswith("_mm"):
                return value, "mm"
            if lower_key.endswith("_m"):
                return value, "m"
            return value, None
    return None, None


def _parse_safety_event(line):
    text = line.strip()
    if not text:
        return None

    if text.startswith("{"):
        try:
            data = json.loads(text)
            msg_type = str(data.get("type", "")).lower()
            if msg_type not in SAFETY_EVENT_JSON_TYPES:
                return None
            event_type = _normalize_safety_event_type(msg_type)
            if event_type is None:
                return None
            value, unit = _extract_safety_value_unit(data)
            return {
                "type": event_type,
                "value": value,
                "unit": unit,
            }
        except Exception:
            return None

    if text.startswith("#"):
        text = text[1:]

    sep = None
    if ":" in text:
        sep = ":"
    elif "," in text:
        sep = ","

    if sep is None:
        raw_type = text
        raw_value = ""
    else:
        raw_type, raw_value = text.split(sep, 1)

    event_type = _normalize_safety_event_type(raw_type)
    if event_type is None:
        return None
    value, unit = _extract_value_and_unit(raw_value)
    return {
        "type": event_type,
        "value": value,
        "unit": unit,
    }


def _build_safety_prompt(event_type, value, unit=None):
    if event_type == "OBSTACLE":
        return _build_obstacle_prompt(value, unit)
    if event_type == "STEP_UP":
        return _utf8(b"\xe5\x89\x8d\xe6\x96\xb9\xe5\x9c\xb0\xe9\x9d\xa2\xe6\x9c\x89\xe5\x87\xb8\xe8\xb5\xb7\xef\xbc\x8c\xe8\xaf\xb7\xe6\x8a\xac\xe8\x84\x9a\xe6\x85\xa2\xe8\xa1\x8c")
    if event_type == "STEP_DOWN":
        return _utf8(b"\xe5\x89\x8d\xe6\x96\xb9\xe5\x9c\xb0\xe9\x9d\xa2\xe6\x9c\x89\xe5\x87\xb9\xe9\x99\xb7\xef\xbc\x8c\xe8\xaf\xb7\xe5\x87\x8f\xe9\x80\x9f\xef\xbc\x8c\xe5\xb0\x8f\xe5\xbf\x83\xe8\xbf\x88\xe6\xad\xa5")
    if event_type == "FALL":
        return _utf8(b"\xe6\xa3\x80\xe6\xb5\x8b\xe5\x88\xb0\xe6\x91\x94\xe5\x80\x92\xef\xbc\x8c\xe6\xad\xa3\xe5\x9c\xa8\xe6\x8a\xa5\xe8\xad\xa6\xef\xbc\x8c\xe8\xaf\xb7\xe4\xbf\x9d\xe6\x8c\x81\xe9\x95\x87\xe5\xae\x9a")
    if event_type == "TURN_LEFT":
        return _utf8(b"\xe8\xaf\xb7\xe7\xa8\x8d\xe5\xbe\xae\xe5\x90\x91\xe5\xb7\xa6\xe8\xb0\x83\xe6\x95\xb4")
    if event_type == "TURN_RIGHT":
        return _utf8(b"\xe8\xaf\xb7\xe7\xa8\x8d\xe5\xbe\xae\xe5\x90\x91\xe5\x8f\xb3\xe8\xb0\x83\xe6\x95\xb4")
    if event_type == "STOP":
        return _utf8(b"\xe8\xaf\xb7\xe5\x81\x9c\xe6\xad\xa2\xe5\x89\x8d\xe8\xbf\x9b")
    return None


def _safety_event_module(event_type):
    if event_type == "OBSTACLE":
        return "ultrasonic"
    if event_type in ("STEP_UP", "STEP_DOWN"):
        return "laser"
    return event_type.lower()


def _build_startup_broadcast_prompt():
    return (
        _utf8(b"\xe8\xaf\xb7\xe7\x94\xa8\xe6\xb8\xa9\xe6\x9a\x96\xe3\x80\x81\xe7\xae\x80\xe7\x9f\xad\xe3\x80\x81\xe6\x9c\x89\xe4\xba\xba\xe6\x96\x87\xe5\x85\xb3\xe6\x80\x80\xe7\x9a\x84\xe8\xaf\xad\xe6\xb0\x94\xe8\xaf\xad\xe9\x9f\xb3\xe6\x92\xad\xe6\x8a\xa5\xef\xbc\x9a")
        + _utf8(b"\xe5\x85\x88\xe8\xaf\xb4\xe4\xb8\x80\xe5\x8f\xa5\xe6\x97\xa9\xe4\xb8\x8a\xe5\xa5\xbd\xe6\x88\x96\xe4\xbd\xa0\xe5\xa5\xbd\xef\xbc\x8c")
        + _utf8(b"\xe7\x84\xb6\xe5\x90\x8e\xe6\x92\xad\xe6\x8a\xa5\xe5\xbd\x93\xe5\x9c\xb0\xe4\xbb\x8a\xe5\xa4\xa9\xe7\x9a\x84\xe5\xa4\xa9\xe6\xb0\x94\xe3\x80\x81\xe6\xb8\xa9\xe5\xba\xa6\xe5\x92\x8c\xe6\x98\xaf\xe5\x90\xa6\xe9\x9c\x80\xe8\xa6\x81\xe5\xb8\xa6\xe4\xbc\x9e\xe6\x88\x96\xe6\xb3\xa8\xe6\x84\x8f\xe9\x98\xb2\xe6\x99\x92\xef\xbc\x8c")
        + _utf8(b"\xe6\x9c\x80\xe5\x90\x8e\xe7\xbb\x99\xe5\x87\xba\xe9\x9d\xa2\xe5\x90\x91\xe5\xaf\xbc\xe7\x9b\xb2\xe6\x9d\x96\xe7\x94\xa8\xe6\x88\xb7\xe7\x9a\x84\xe5\x87\xba\xe9\x97\xa8\xe6\xb3\xa8\xe6\x84\x8f\xe4\xba\x8b\xe9\xa1\xb9\xef\xbc\x8c")
        + _utf8(b"\xe6\x8f\x90\xe9\x86\x92\xe6\x85\xa2\xe8\xa1\x8c\xe3\x80\x81\xe6\xb3\xa8\xe6\x84\x8f\xe8\xb7\xaf\xe5\x8f\xa3\xe5\x92\x8c\xe8\x84\x9a\xe4\xb8\x8b\xe9\x9a\x9c\xe7\xa2\x8d\xe3\x80\x82")
        + _utf8(b"\xe8\xaf\xb7\xe6\x8e\xa7\xe5\x88\xb6\xe5\x9c\xa8\xe5\x8d\x81\xe4\xba\x94\xe7\xa7\x92\xe4\xbb\xa5\xe5\x86\x85\xe3\x80\x82")
    )


def _extract_xiaozhi_command(line):
    line = line.strip()
    if not line:
        return None

    if line.startswith("{"):
        try:
            data = json.loads(line)
            msg_type = str(data.get("type", "")).lower()
            if msg_type not in XIAOZHI_COMMAND_JSON_TYPES:
                return None
            for key in XIAOZHI_COMMAND_TEXT_KEYS:
                if key in data:
                    text = str(data.get(key, "")).strip()
                    return text or None
        except Exception:
            return None

    parts = line.split(",", 1)
    if len(parts) == 2 and parts[0].strip().upper() in XIAOZHI_COMMAND_PREFIXES:
        text = parts[1].strip()
        return text or None
    return None


def _parse_position(line):
    line = line.strip()
    if not line:
        return None

    if line.startswith("{"):
        try:
            data = json.loads(line)
        except Exception:
            return None
        if "lat" not in data or "lng" not in data:
            return None
    else:
        parts = line.split(",")
        if parts[0].strip().upper() == "POS":
            parts = parts[1:]
        if len(parts) == 1 and parts[0].strip().upper() == "NO_FIX":
            data = {"no_fix": True}
            data["device_id"] = MQTT_CLIENT_ID
            data["ts"] = utime.time()
            return data
        if len(parts) < 2:
            return None
        try:
            data = {
                "lat": float(parts[0]),
                "lng": float(parts[1]),
            }
            if len(parts) >= 3:
                data["speed"] = float(parts[2])
        except Exception:
            return None

    data["device_id"] = MQTT_CLIENT_ID
    data["ts"] = utime.time()
    return data


class Led(object):

    def __init__(self, GPIOn):
        self.__led = Pin(
            getattr(Pin, 'GPIO{}'.format(GPIOn)),
            Pin.OUT,
            Pin.PULL_PD,
            0
        )
        self.__off_period = 1000
        self.__on_period = 1000
        self.__count = 0
        self.__running_cond = Condition()
        self.__blink_thread = None
        self.off()

    @property
    def status(self):
        with self.__running_cond:
            return self.__led.read()

    def on(self):
        with self.__running_cond:
            self.__count = 0
            return self.__led.write(1)

    def off(self):
        with self.__running_cond:
            self.__count = 0
            return self.__led.write(0)

    def blink(self, on_period=50, off_period=50, count=None):
        if not isinstance(count, (int, type(None))):
            raise TypeError('count must be int or None type')
        with self.__running_cond:
            if self.__blink_thread is None:
                self.__blink_thread = Thread(target=self.__blink_thread_worker)
                self.__blink_thread.start()
            self.__on_period = on_period
            self.__off_period = off_period
            self.__count = count
            self.__running_cond.notify_all()

    def __blink_thread_worker(self):
        while True:
            with self.__running_cond:
                if self.__count is not None:
                    self.__running_cond.wait_for(lambda: self.__count is None or self.__count > 0)
                status = self.__led.read()
                self.__led.write(1 - status)
                utime.sleep_ms(self.__on_period if status else self.__off_period)
                self.__led.write(status)
                utime.sleep_ms(self.__on_period if status else self.__off_period)
                if self.__count is not None:
                    self.__count -= 1



class Application(object):

    def __init__(self):
        # 鍒濆鍖栧敜閱掓寜閿?
        self.gpio27 =Pin(Pin.GPIO27, Pin.OUT, Pin.PULL_DISABLE, 1)   
        self.talk_key = ExtInt(ExtInt.GPIO27, ExtInt.IRQ_RISING_FALLING, ExtInt.PULL_PU, self.on_talk_key_click, 50)
        
        # 鍒濆鍖?led; write(1) 浜紱 write(0) 鐏?
        self.chat_led = Led(29) 

        # 鍒濆鍖栧厖鐢电鐞?
        self.charge_manager = ChargeManager()

        # 鍒濆鍖栭煶棰戠鐞?
        self.audio_manager = AudioManager()
        self.audio_manager.set_kws_cb(self.on_keyword_spotting)
        self.audio_manager.set_vad_cb(self.on_voice_activity_detection)

        # 鍒濆鍖栫綉缁滅鐞?
        self.net_manager = NetManager() if NETWORK_MANAGER_ENABLED else None

        # 鍒濆鍖栦换鍔¤皟搴﹀櫒
        self.task_manager = TaskManager()

        # 灏忔櫤鍗忚闇€瑕佺綉缁滐紝鎸夐渶鍒濆鍖栵紝閬垮厤娌℃彃鍗℃椂闃诲鏈湴涓插彛/TTS銆?        self.__protocol = None

        self.__working_thread = None
        self.__stm32_thread = None
        self.__mqtt = None
        self.__local_tts = None
        self.__tts_thread = None
        self.__last_module_alert_ms = {}
        self.__fall_pending = False
        self.__fall_pending_ms = 0
        self.__last_valid_position = None
        self.__session_id = "boot-{}".format(utime.ticks_ms())
        self.__record_thread = None
        self.__record_thread_stop_event = Event()
        self.__voice_activity_event = Event()
        self.__keyword_spotting_event = Event()

        if OBSTACLE_LOCAL_TTS_ENABLED:
            self.__local_tts = self.audio_manager
            logger.info("local tts ready")

    def __ensure_protocol(self):
        if not XIAOZHI_ENABLED:
            logger.warn("xiaozhi disabled")
            return False
        if self.__protocol is not None:
            return True
        try:
            self.__protocol = WebSocketClient()
            self.__protocol.set_callback(
                audio_message_handler=self.on_audio_message,
                json_message_handler=self.on_json_message
            )
            logger.info("xiaozhi protocol ready")
            return True
        except Exception as e:
            self.__protocol = None
            logger.error("xiaozhi protocol init failed", repr(e))
            return False
        
    def setvolumedown(self,args):
        print("setvolumedown")
        return self.audio_manager.setvolume_down()
    
    def setvolumeup(self,args):
        print("setvolumeup")
        return self.audio_manager.setvolume_up()

    def __record_thread_handler(self):
        # Keep reading audio so KWS/VAD callbacks can work.
        logger.debug("record thread handler enter")
        while not self.__record_thread_stop_event.is_set():
            self.audio_manager.opus_read()
            utime.sleep_ms(5)
        logger.debug("record thread handler exit")

    def start_kws(self):
        self.audio_manager.start_kws()
        self.__record_thread_stop_event.clear()
        self.__record_thread = Thread(target=self.__record_thread_handler)
        self.__record_thread.start(stack_size=64)
    
    def stop_kws(self):
        self.__record_thread_stop_event.set()
        self.__record_thread.join()
        self.audio_manager.stop_kws()

    def start_vad(self):
        self.audio_manager.start_vad()
    
    def stop_vad(self):
        self.audio_manager.stop_vad()

    def __working_thread_handler(self):
        t = Thread(target=self.__chat_process)
        t.start(stack_size=64)
        t.join()

    def test_audio_play(self):
        # just for test
        global audio_data, audio_data_length_list
        total = 0
        for _ in range(10000 // 60):
            data = self.audio_manager.opus_read()
            audio_data += data
            audio_data_length_list.append(len(data))
        for count in audio_data_length_list:
            self.audio_manager.opus_write(audio_data[total:total+count])
            total += count

    def __chat_process(self):
        if not self.__ensure_protocol():
            logger.warn("xiaozhi unavailable, chat skipped")
            return
        logger.debug("chat process enter.")
        self.charge_manager.enable_charge()
        try:
            with self.__protocol:
                self.__protocol.hello()
                self.__protocol.wakeword_detected("灏忔櫤")
                is_listen_flag = False
                while True:
                    if self.__voice_activity_event.is_set():
                        data = self.audio_manager.opus_read()
                        # 鏈変汉澹?
                        if not is_listen_flag:
                            self.__protocol.abort()
                            self.__protocol.listen("start")
                            is_listen_flag = True
                        self.__protocol.send(data)
                        # logger.debug("send opus data to server")
                    else:
                        if is_listen_flag:
                            self.__protocol.listen("stop")
                            is_listen_flag = False
                    # logger.debug("read opus data length: {}".format(len(data)))
                    if not self.__protocol.is_state_ok():
                        break
                    utime.sleep_ms(1)
        except Exception as e:
            logger.debug("working thread handler got Exception: {}".format(repr(e)))
        finally:
            self.chat_led.off()
        self.charge_manager.disable_charge()
        logger.debug("chat process exit.")

    def __xiaozhi_text_thread_handler(self, prompt):
        if not XIAOZHI_TEXT_INPUT_ENABLED:
            logger.warn("xiaozhi text input disabled, prompt not sent", prompt)
            return
        if not self.__ensure_protocol():
            logger.warn("xiaozhi unavailable, prompt not sent", prompt)
            return
        logger.debug("xiaozhi text process enter.")
        self.charge_manager.enable_charge()
        try:
            with self.__protocol:
                self.__protocol.hello()
                self.__protocol.wakeword_detected(prompt)
                start = utime.ticks_ms()
                while self.__protocol.is_state_ok():
                    if utime.ticks_diff(utime.ticks_ms(), start) > OBSTACLE_ALERT_PLAY_MS:
                        break
                    utime.sleep_ms(100)
        except Exception as e:
            logger.debug("xiaozhi text process got Exception: {}".format(repr(e)))
        finally:
            self.chat_led.off()
            self.charge_manager.disable_charge()
        logger.debug("xiaozhi text process exit.")

    def __speak_local_tts(self, text):
        if self.__local_tts is None:
            logger.warn("local tts unavailable", text)
            return False
        had_opus = hasattr(self.audio_manager, "opus")
        try:
            self.audio_manager.setvolume(OBSTACLE_LOCAL_TTS_VOLUME)
            try:
                speed_result = self.audio_manager.set_tts_speed(OBSTACLE_LOCAL_TTS_SPEED)
                logger.info("local tts speed", OBSTACLE_LOCAL_TTS_SPEED, "result", speed_result)
            except Exception as ee:
                logger.warn("set local tts speed failed", repr(ee))
            self.chat_led.blink(250, 250)
            if had_opus:
                try:
                    self.audio_manager.close_opus()
                except Exception as ee:
                    logger.warn("close opus before tts failed", repr(ee))
            result = self.audio_manager.tts_play(
                text,
                OBSTACLE_LOCAL_TTS_PRIORITY,
                OBSTACLE_LOCAL_TTS_BREAKIN,
                OBSTACLE_LOCAL_TTS_MODE_UTF8
            )
            logger.info("local tts play", text, "result", result)
            utime.sleep_ms(LOCAL_TTS_POST_PLAY_SLEEP_MS)
            return result in (0, None)
        except Exception as e:
            logger.error("local tts play failed", repr(e))
            return False
        finally:
            if had_opus:
                try:
                    self.audio_manager.open_opus()
                except Exception as ee:
                    logger.warn("reopen opus after tts failed", repr(ee))
            self.chat_led.off()

    def __start_local_tts(self, text, force=False):
        if self.__tts_thread is not None and self.__tts_thread.is_running():
            if not force:
                logger.warn("local tts busy, alert skipped")
                return False
            logger.warn("local tts busy, force priority alert")
            try:
                self.audio_manager.stop()
            except Exception as e:
                logger.warn("stop audio before priority tts failed", repr(e))
            return self.__speak_local_tts(text)
        self.__tts_thread = Thread(target=self.__speak_local_tts, args=(text,))
        self.__tts_thread.start(stack_size=32)
        return True

    def __startup_broadcast_thread_handler(self):
        utime.sleep_ms(STARTUP_BROADCAST_DELAY_MS)
        logger.info("startup broadcast")
        self.__start_xiaozhi_text(
            _build_startup_broadcast_prompt(),
            "xiaozhi busy, startup broadcast skipped"
        )

    def __mqtt_connect(self):
        client = MQTTClient(
            MQTT_CLIENT_ID,
            MQTT_HOST,
            port=MQTT_PORT,
            user=MQTT_USER,
            password=MQTT_PASS,
            keepalive=60,
            ssl=True,
            reconn=True,
        )
        client.connect()
        logger.info("mqtt connected")
        return client

    def __publish_position(self, data):
        if not MQTT_POSITION_UPLOAD_ENABLED:
            logger.info("mqtt position upload disabled", data)
            return
        data["session_id"] = self.__session_id
        payload = json.dumps(data)
        try:
            if self.__mqtt is None:
                self.__mqtt = self.__mqtt_connect()
            self.__mqtt.publish(MQTT_TOPIC, payload, qos=0)
            logger.info("mqtt publish", payload)
        except Exception as e:
            logger.error("mqtt publish failed", repr(e))
            try:
                self.__mqtt = self.__mqtt_connect()
                self.__mqtt.publish(MQTT_TOPIC, payload, qos=0)
                logger.info("mqtt publish", payload)
            except Exception as ee:
                logger.error("mqtt reconnect failed", repr(ee))
                self.__mqtt = None

    def __handle_stm32_line(self, line):
        data = _parse_position(line)
        if data:
            if data.get("no_fix"):
                if self.__fall_pending and self.__last_valid_position is not None:
                    data = self.__last_valid_position.copy()
                    data["source"] = "fall"
                    data["alarm"] = "FALL"
                    data["fall"] = True
                    data["alarm_ts"] = self.__fall_pending_ms
                    data["gps_status"] = "NO_FIX"
                    data["fallback"] = True
                    data["ts"] = utime.time()
                    self.__fall_pending = False
                    logger.warn("fall uses last valid position because gps no fix", data)
                    self.__publish_position(data)
                elif self.__fall_pending:
                    logger.warn("fall position pending, gps no fix and no cached position")
                else:
                    logger.info("position no fix ignored")
                return

            self.__last_valid_position = data.copy()
            if self.__fall_pending:
                data["source"] = "fall"
                data["alarm"] = "FALL"
                data["fall"] = True
                data["alarm_ts"] = self.__fall_pending_ms
                self.__fall_pending = False
            else:
                data["source"] = "gps"
            self.__publish_position(data)
            return

        command = _extract_xiaozhi_command(line)
        if command:
            logger.info("xiaozhi command", command)
            if XIAOZHI_ENABLED:
                self.__start_xiaozhi_text(command, "xiaozhi busy, command skipped")
            else:
                logger.warn("xiaozhi disabled, command ignored")
            return

        event = _parse_safety_event(line)
        if event is None:
            return

        event_type = event["type"]
        if event_type == "NORMAL":
            logger.info("safety normal")
            return

        prompt = _build_safety_prompt(event_type, event["value"], event.get("unit"))
        if prompt is None:
            return

        now = utime.ticks_ms()
        event_module = _safety_event_module(event_type)
        force_alert = event_type == "FALL"
        if force_alert:
            self.__fall_pending = True
            self.__fall_pending_ms = now
        if not force_alert:
            last_alert_ms = self.__last_module_alert_ms.get(event_module)
            if last_alert_ms is not None and \
                    utime.ticks_diff(now, last_alert_ms) < SAFETY_MODULE_SUPPRESS_MS:
                logger.info("safety module skipped", event_module, event_type, event["value"])
                return

        logger.info("safety alert", event_module, event_type, event["value"])
        if self.__start_local_tts(prompt, force=force_alert) and not force_alert:
            self.__last_module_alert_ms[event_module] = now

    def __start_xiaozhi_text(self, prompt, busy_message):
        if not XIAOZHI_ENABLED:
            logger.warn("xiaozhi disabled, prompt ignored", prompt)
            return
        if self.__working_thread is not None and self.__working_thread.is_running():
            logger.warn(busy_message)
            return
        self.__working_thread = Thread(
            target=self.__xiaozhi_text_thread_handler,
            args=(prompt,)
        )
        self.__working_thread.start(stack_size=64)

    def __wait_startup_network_ready(self, timeout_sec):
        try:
            import checkNet
        except Exception as e:
            logger.warn("checkNet import failed", repr(e))
            return False

        start = utime.ticks_ms()
        timeout_ms = timeout_sec * 1000
        while utime.ticks_diff(utime.ticks_ms(), start) < timeout_ms:
            try:
                if checkNet.waitNetworkReady(10) == (3, 1):
                    logger.info("startup network ready")
                    return True
            except Exception as e:
                logger.warn("startup network wait failed", repr(e))
            utime.sleep(2)
        logger.warn("startup network timeout")
        return False

    def __sync_startup_time(self):
        if not self.__wait_startup_network_ready(STARTUP_TIME_SYNC_TIMEOUT_SEC):
            return False

        try:
            import ntptime
        except Exception as e:
            logger.error("ntptime import failed", repr(e))
            return False

        try:
            ntptime.sethost(STARTUP_NTP_HOST)
        except Exception as e:
            logger.warn("ntp host set failed", repr(e))

        start = utime.ticks_ms()
        timeout_ms = STARTUP_TIME_SYNC_TIMEOUT_SEC * 1000
        while utime.ticks_diff(utime.ticks_ms(), start) < timeout_ms:
            try:
                try:
                    result = ntptime.settime(STARTUP_TIMEZONE, 1, 10)
                except TypeError:
                    try:
                        result = ntptime.settime(STARTUP_TIMEZONE)
                    except TypeError:
                        result = ntptime.settime()
                if result in (0, None):
                    year = utime.localtime()[0]
                    if year >= 2024:
                        logger.info("startup time synced")
                        return True
                logger.warn("startup ntp sync failed", result)
            except Exception as e:
                logger.warn("startup ntp sync error", repr(e))
            utime.sleep(5)
        logger.warn("startup time sync timeout")
        return False

    def __startup_light_strip_thread_handler(self, uart):
        if not STARTUP_LIGHT_STRIP_ENABLED:
            return
        if not self.__sync_startup_time():
            logger.warn("startup light strip skipped, time not synced")
            return

        now = utime.localtime()
        logger.info(
            "startup local time",
            "%04d-%02d-%02d %02d:%02d:%02d" % (
                now[0], now[1], now[2], now[3], now[4], now[5]
            )
        )
        if now[3] < STARTUP_LIGHT_STRIP_HOUR:
            logger.info("startup light strip skipped before hour", STARTUP_LIGHT_STRIP_HOUR)
            return

        try:
            uart.write(STARTUP_LIGHT_STRIP_SIGNAL.encode())
            logger.info("startup light strip signal sent", STARTUP_LIGHT_STRIP_SIGNAL.strip())
        except Exception as e:
            logger.error("startup light strip signal failed", repr(e))

    def __stm32_uart_thread_handler(self):
        try:
            uart = UART(STM32_UART_ID, STM32_UART_BAUD, 8, 0, 1, 0)
        except Exception as e:
            logger.error("stm32 uart init failed", repr(e))
            return

        buf = b""
        logger.info("stm32 uart ready")
        Thread(target=self.__startup_light_strip_thread_handler, args=(uart,)).start(stack_size=32)
        while True:
            try:
                if uart.any():
                    buf += uart.read(uart.any())
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        line = raw.decode().strip()
                        logger.info("stm32", line)
                        self.__handle_stm32_line(line)
                utime.sleep_ms(50)
            except Exception as e:
                logger.error("stm32 uart error", repr(e))
                utime.sleep(1)

    def on_talk_key_click(self, args):
        args[1]=self.gpio27.read()
        logger.info("on_talk_key_click: ", args)
        if not XIAOZHI_ENABLED:
            logger.warn("xiaozhi disabled, talk key ignored")
            self.chat_led.off()
            self.__voice_activity_event.clear()
            return
        if args[1] == 0:
            # 鎸夐敭鎸変笅
            self.chat_led.on()
            self.__voice_activity_event.set()  # 鏈変汉澹?
        else:
            # 鎸夐敭鎶捣
            self.chat_led.off()
            self.__voice_activity_event.clear()  # 鏃犱汉澹?
        if self.__working_thread is not None and self.__working_thread.is_running():
            return
        self.__working_thread = Thread(target=self.__working_thread_handler)
        self.__working_thread.start()
        
    def on_keyword_spotting(self, state):
        logger.info("on_keyword_spotting: {}".format(state))
        if not XIAOZHI_ENABLED:
            logger.warn("xiaozhi disabled, keyword ignored")
            return
        if state[0] == 0:
            # 鍞ら啋璇嶈Е鍙?
            if self.__working_thread is not None and self.__working_thread.is_running():
                return
            self.__working_thread = Thread(target=self.__working_thread_handler)
            self.__working_thread.start()
            self.__keyword_spotting_event.clear()
        else:
            self.__keyword_spotting_event.set()

    def on_voice_activity_detection(self, state):
        logger.info("on_voice_activity_detection: {}".format(state))
        if state == 1:
            self.__voice_activity_event.set()  # 鏈変汉澹?
        else:
            self.__voice_activity_event.clear()  # 鏃犱汉澹?

    def on_audio_message(self, raw):
        self.audio_manager.opus_write(raw)

    def on_json_message(self, msg):
        handler = getattr(self, "handle_{}_message".format(msg["type"]), None)
        if handler is None:
            logger.debug("unhandled json message: {}".format(msg))
            return
        return handler(msg)

    def handle_stt_message(self, msg):
        logger.debug("handle_stt_message: {}".format(msg))

    def handle_tts_message(self, msg):
        state = msg["state"]
        if state == "start":
            self.chat_led.blink(250, 250)
        elif state == "stop":
            self.chat_led.off()
        else:
            pass

    def handle_llm_message(self, msg):
        logger.debug("handle_llm_message: {}".format(msg))

    def handle_alert_message(self, msg):
        logger.warn("handle_alert_message: {}".format(msg))
    
    def handle_iot_message(self, msg):
        logger.debug("handle_iot_message: {}".format(msg))
        
    def handle_mcp_message(self, msg):
        print("msg: ", msg)
        data=msg.to_bytes()

        # 瑙ｆ瀽JSON瀛楃涓蹭负瀛楀吀
        data_dict = json.loads(data)
        id=1
        # 鎻愬彇method鍐呭
        method = data_dict['payload']['method']
        # arguments = data_dict['payload']["arguments"]
        if 'id' in data_dict['payload']:
            id=data_dict['payload']['id']
        print("MCP璇锋眰: ",method)
        if method == "initialize":
            self.__protocol.mcp_initialize()
        elif method == "tools/list":
            self.__protocol.mcp_tools_list()
        elif method =="tools/call":
            handle =data_dict['payload']['params']['name']
            
            if handle == "self.setvolume_down()":     
                print("褰撳墠闊抽噺澶у皬",self.audio_manager.setvolume_down())
            elif handle == "self.setvolume_up()":
                print("褰撳墠闊抽噺澶у皬",self.audio_manager.setvolume_up())
            elif handle == "self.setvolume_close()":
                print("褰撳墠闊抽噺澶у皬",self.audio_manager.setvolume_close())
            elif handle == "self.setvolume()":
                arguments = data_dict['payload']["params"]["arguments"]["volume"]
                print("褰撳墠闊抽噺澶у皬",arguments,self.audio_manager.setvolume(arguments))
            elif handle == "self.new_name()":
                arguments = data_dict['payload']["params"]["arguments"]["name"]
                print("name:",self.audio_manager.new_name(arguments))
            self.__protocol.mcp_tools_call(tool_name=handle,req_id=id)

    def run(self):
        logger.info(
            "app version",
            APP_VERSION,
            "mqtt",
            MQTT_POSITION_UPLOAD_ENABLED,
            "tts_speed",
            OBSTACLE_LOCAL_TTS_SPEED,
            "session",
            self.__session_id,
        )
        self.charge_manager.enable_charge()
        self.audio_manager.open_opus()
        if VOICE_WAKEUP_ENABLED:
            try:
                self.start_kws()
                logger.info("kws ready")
            except Exception as e:
                logger.error("start kws failed", repr(e))
            try:
                self.start_vad()
                logger.info("vad ready")
            except Exception as e:
                logger.error("start vad failed", repr(e))
        else:
            logger.info("voice wakeup disabled, use talk key")
        self.talk_key.enable()
        self.__stm32_thread = Thread(target=self.__stm32_uart_thread_handler)
        self.__stm32_thread.start(stack_size=32)
        if STARTUP_BROADCAST_ENABLED:
            Thread(target=self.__startup_broadcast_thread_handler).start(stack_size=32)


def test_line(line):
    return app._Application__handle_stm32_line(line)


def test_pos(lat=39.916527, lng=116.397128, speed=0.86):
    return test_line("POS,{},{},{}".format(lat, lng, speed))


def test_obs(distance=1.5):
    return test_line("OBS,{}".format(distance))


def test_step_up(value=0.12):
    return test_line("TUQI,{}".format(value))


def test_step_down(value=0.15):
    return test_line("AOXIAN,{}".format(value))


def test_fall():
    return test_line("FALL")


def test_standard_event():
    return test_line("#OBSTACLE:0.6")


def test_tts(text=None):
    if text is None:
        text = _utf8(b"\xe5\x89\x8d\xe6\x96\xb9\xe6\x9c\x89\xe9\x9a\x9c\xe7\xa2\x8d\xe7\x89\xa9\xef\xbc\x8c\xe6\xb3\xa8\xe6\x84\x8f\xe9\x81\xbf\xe8\xae\xa9")
    return app._Application__speak_local_tts(text)


def test_cmd(text=None):
    if text is None:
        text = _utf8(b"\xe8\xaf\xb7\xe7\x9b\xb4\xe6\x8e\xa5\xe8\xaf\xad\xe9\x9f\xb3\xe6\x92\xad\xe6\x8a\xa5\xef\xbc\x9a\xe7\x9b\xb4\xe8\xa1\x8c")
    return test_line("CMD," + text)


if __name__ == "__main__":
    app = Application()
    globals()["app"] = app
    app.run()






