import threading
import time
import serial
import csv
import pandas as pd
from datetime import datetime
from pymavlink import mavutil
import queue
import sys
import os
import re

# ------------------ CONFIGURATION ------------------
FC_PORT = 'COM18'
ARDUINO_PORT = 'COM19'
BAUD_RATE = 115200
ARDUINO_BAUD = 9600
SAMPLE_RATE = 100  # samples per second
CSV_FILE = f'thrust_data_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv'
EXCEL_FILE = CSV_FILE.replace('.csv', '.xlsx')
# ---------------------------------------------------


class ThrustMeasurementSystem:
    def __init__(self):
        self.running = False
        self.data_queue = queue.Queue()
        self.csv_writer = None
        self.csv_file_handle = None

        self.latest_fc_data = {
            'timestamp': None,
            'throttle_percent': 0,
            'battery_voltage': 0,
            'current': 0,
            'rpm': 0,
            'temp': 0
        }
        self.latest_arduino_data = {
            'timestamp': None,
            'arduino_elapsed_ms': 0,
            'raw_value': None,
            'thrust_grams': 0,
            'thrust_newtons': 0
        }

        self.data_ready_event = threading.Event()
        self.shutdown_event = threading.Event()
        self.fc_connection = None
        self.arduino_connection = None
        self.arduino_start_time = None

    # ---------------- CONNECTIONS ----------------
    def initialize_connections(self):
        try:
            print(f"Connecting to Flight Controller on {FC_PORT}...")
            self.fc_connection = mavutil.mavlink_connection(FC_PORT, baud=BAUD_RATE)
            print("Waiting for flight controller heartbeat...")
            self.fc_connection.wait_heartbeat()
            print(f"Flight Controller connected - System ID: {self.fc_connection.target_system}")
            self.request_data_streams()
        except Exception as e:
            print(f"Error connecting to Flight Controller: {e}")
            return False

        try:
            print(f"Connecting to Arduino on {ARDUINO_PORT}...")
            self.arduino_connection = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=1)
            time.sleep(2)
            self.arduino_start_time = datetime.now()
            print("Arduino connected successfully")
        except Exception as e:
            print(f"Error connecting to Arduino: {e}")
            return False

        return True

    def request_data_streams(self):
        # Ask FC to send telemetry and throttle info
        self.fc_connection.mav.request_data_stream_send(
            self.fc_connection.target_system,
            self.fc_connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
            SAMPLE_RATE,
            1
        )
        self.fc_connection.mav.request_data_stream_send(
            self.fc_connection.target_system,
            self.fc_connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,
            SAMPLE_RATE,
            1
        )
        try:
            self.fc_connection.mav.request_data_stream_send(
                self.fc_connection.target_system,
                self.fc_connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_BATTERY_STATUS,
                SAMPLE_RATE,
                1
            )
        except AttributeError:
            self.fc_connection.mav.request_data_stream_send(
                self.fc_connection.target_system,
                self.fc_connection.target_component,
                147,
                SAMPLE_RATE,
                1
            )

        self.fc_connection.mav.command_long_send(
            self.fc_connection.target_system,
            self.fc_connection.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0, 11030, 100000, 0, 0, 0, 0, 0
        )

    # ---------------- CSV SETUP ----------------
    def setup_csv_logging(self):
        try:
            self.csv_file_handle = open(CSV_FILE, 'w', newline='')
            fieldnames = [
                'timestamp', 'throttle_percent', 'battery_voltage_v',
                'current_a', 'rpm', 'esc_temp_c', 'thrust_grams', 'thrust_newtons',
                'raw_value', 'arduino_elapsed_ms', 'fc_timestamp', 'arduino_timestamp'
            ]
            self.csv_writer = csv.DictWriter(self.csv_file_handle, fieldnames=fieldnames)
            self.csv_writer.writeheader()
            print(f"CSV logging initialized: {CSV_FILE}")
            return True
        except Exception as e:
            print(f"Error setting up CSV logging: {e}")
            return False

    # ---------------- ARDUINO PARSER ----------------
    def parse_arduino_data(self, line):
        try:
            pattern = r'Timestamp \(ms\): (\d+), Thrust: (-?\d+\.?\d*) g'
            match = re.match(pattern, line)
            if match:
                elapsed_ms = int(match.group(1))
                thrust_grams = float(match.group(2))
                thrust_newtons = thrust_grams * 0.00980665
                return {
                    'arduino_elapsed_ms': elapsed_ms,
                    'raw_value': None,
                    'thrust_grams': thrust_grams,
                    'thrust_newtons': thrust_newtons
                }
            else:
                return None
        except Exception as e:
            print(f"Error parsing Arduino data '{line}': {e}")
            return None

    # ---------------- FLIGHT CONTROLLER THREAD ----------------
    def fc_data_thread(self):
        print("Flight Controller data thread started", flush=True)
        while not self.shutdown_event.is_set():
            try:
                msg = self.fc_connection.recv_match(timeout=0.1)
                if msg:
                    timestamp = datetime.now()

                    if msg.get_type() == 'ESC_TELEMETRY_1_TO_4':
                        rpm_list = getattr(msg, 'rpm', None)
                        current_list = getattr(msg, 'current', None)
                        temperature_list = getattr(msg, 'temperature', None)
                        rpm = rpm_list[0] if rpm_list and len(rpm_list) > 0 else 0
                        current = current_list[0] / 100.0 if current_list and len(current_list) > 0 else 0
                        esc_temp = temperature_list[0] if temperature_list and len(temperature_list) > 0 else 0

                        self.latest_fc_data.update({
                            'timestamp': timestamp,
                            'rpm': rpm,
                            'current': current,
                            'temp': esc_temp
                        })

                    elif msg.get_type() == 'SERVO_OUTPUT_RAW':
                        throttle_pwm = msg.servo1_raw
                        throttle_percent = max(0, min(100, (throttle_pwm - 1000) / 10.0))
                        self.latest_fc_data.update({
                            'timestamp': timestamp,
                            'throttle_percent': throttle_percent
                        })

                    elif msg.get_type() == 'SYS_STATUS':
                        battery_voltage = msg.voltage_battery / 1000.0 if msg.voltage_battery != 65535 else 0
                        self.latest_fc_data.update({
                            'timestamp': timestamp,
                            'battery_voltage': battery_voltage
                        })

            except Exception as e:
                if not self.shutdown_event.is_set():
                    print(f"Error in FC thread: {e}")
                break

    # ---------------- ARDUINO THREAD ----------------
    def arduino_data_thread(self):
        print("Arduino data thread started", flush=True)
        while not self.shutdown_event.is_set():
            try:
                if self.arduino_connection.in_waiting > 0:
                    line = self.arduino_connection.readline()
                    decoded_line = line.decode('utf-8', errors='ignore').strip()
                    if decoded_line and 'Timestamp (ms):' in decoded_line:
                        parsed = self.parse_arduino_data(decoded_line)
                        if parsed:
                            self.latest_arduino_data.update({'timestamp': datetime.now(), **parsed})
                time.sleep(1 / SAMPLE_RATE)
            except Exception as e:
                if not self.shutdown_event.is_set():
                    print(f"Error in Arduino thread: {e}")
                break

    # ---------------- REAL-TIME DISPLAY ----------------
    def display_data_thread(self):
        print("Real-time display thread started")
        while not self.shutdown_event.is_set():
            fc = self.latest_fc_data
            arduino = self.latest_arduino_data

            fc_ts = fc['timestamp'].strftime('%H:%M:%S.%f')[:-3] if fc['timestamp'] else '--'
            arduino_ts = arduino['timestamp'].strftime('%H:%M:%S.%f')[:-3] if arduino['timestamp'] else '--'

            fc_str = (f"FC: {fc_ts} | {fc['throttle_percent']:.1f}% | "
                      f"{fc['battery_voltage']:.2f}V | {fc['current']:.2f}A | "
                      f"{fc.get('rpm', 0):.0f} RPM | {fc.get('temp', 0):.1f}°C")
            arduino_str = (f"Arduino: {arduino_ts} | Thrust={arduino['thrust_grams']:.2f} g")

            print(f"{fc_str}  |  {arduino_str}")
            time.sleep(1 / SAMPLE_RATE)

    # ---------------- LOGGING THREAD ----------------
    def data_logger_thread(self):
        print("Data logger thread started", flush=True)
        last_fc_ts = None
        last_arduino_ts = None

        while not self.shutdown_event.is_set():
            try:
                fc_ts = self.latest_fc_data['timestamp']
                arduino_ts = self.latest_arduino_data['timestamp']

                if fc_ts != last_fc_ts or arduino_ts != last_arduino_ts:
                    log_entry = {
                        'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3],
                        'throttle_percent': self.latest_fc_data['throttle_percent'],
                        'battery_voltage_v': self.latest_fc_data['battery_voltage'],
                        'current_a': self.latest_fc_data['current'],
                        'rpm': self.latest_fc_data['rpm'],
                        'esc_temp_c': self.latest_fc_data.get('temp', 0),
                        'thrust_grams': self.latest_arduino_data['thrust_grams'],
                        'thrust_newtons': self.latest_arduino_data['thrust_newtons'],
                        'raw_value': self.latest_arduino_data['raw_value'],
                        'arduino_elapsed_ms': self.latest_arduino_data['arduino_elapsed_ms'],
                        'fc_timestamp': fc_ts.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] if fc_ts else '',
                        'arduino_timestamp': arduino_ts.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] if arduino_ts else ''
                    }

                    if self.csv_writer:
                        self.csv_writer.writerow(log_entry)
                        self.csv_file_handle.flush()

                    last_fc_ts = fc_ts
                    last_arduino_ts = arduino_ts

                time.sleep(1 / SAMPLE_RATE)

            except Exception as e:
                if not self.shutdown_event.is_set():
                    print(f"Error in logger thread: {e}")
                break

    # ---------------- HEARTBEAT THREAD ----------------
    def heartbeat_thread(self):
        while not self.shutdown_event.is_set():
            try:
                if self.fc_connection:
                    self.fc_connection.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0, 0, 0
                    )
                time.sleep(1)
            except Exception as e:
                if not self.shutdown_event.is_set():
                    print(f"Error in heartbeat thread: {e}")
                break

    # ---------------- CSV → EXCEL CONVERTER ----------------
    def convert_csv_to_excel(self):
        try:
            print(f"Converting {CSV_FILE} to Excel format with interpolation...")
            df = pd.read_csv(CSV_FILE)

            df['timestamp'] = pd.to_datetime(df['timestamp'])
            df.sort_values('timestamp', inplace=True)

            df['thrust_grams'] = df['thrust_grams'].interpolate(method='linear')
            df['thrust_newtons'] = df['thrust_newtons'].interpolate(method='linear')

            with pd.ExcelWriter(EXCEL_FILE, engine='openpyxl') as writer:
                df.to_excel(writer, sheet_name='Thrust_Data', index=False)
                worksheet = writer.sheets['Thrust_Data']

                for column in worksheet.columns:
                    max_length = 0
                    column_letter = column[0].column_letter
                    for cell in column:
                        if cell.value:
                            max_length = max(max_length, len(str(cell.value)))
                    worksheet.column_dimensions[column_letter].width = min(max_length + 2, 20)

            print(f"Excel file created with interpolated data: {EXCEL_FILE}")
            return True
        except Exception as e:
            print(f"Error converting to Excel: {e}")
            return False

    # ---------------- CONTROL ----------------
    def start_measurement(self):
        print("Starting Thrust Measurement System...")
        print("Arduino Output Format: 'Timestamp (ms): X, Thrust: Z.ZZZ g'")

        if not self.initialize_connections():
            print("Failed to initialize connections")
            return False

        if not self.setup_csv_logging():
            print("Failed to setup CSV logging")
            return False

        self.running = True
        threads = [
            threading.Thread(target=self.fc_data_thread, name="FC_Data"),
            threading.Thread(target=self.arduino_data_thread, name="Arduino_Data"),
            threading.Thread(target=self.data_logger_thread, name="Data_Logger"),
            threading.Thread(target=self.heartbeat_thread, name="Heartbeat"),
            threading.Thread(target=self.display_data_thread, name="Display_Data")
        ]

        for t in threads:
            t.daemon = True
            t.start()

        print("All threads started successfully. Press Ctrl+C to stop measurement...")
        print("-" * 80)

        try:
            while self.running:
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\nShutdown requested by user...")
            self.stop_measurement()

        for t in threads:
            if t.is_alive():
                t.join(timeout=1)

        print("Measurement system stopped")
        return True

    def stop_measurement(self):
        print("Stopping measurement system...")
        self.shutdown_event.set()
        self.running = False

        if self.arduino_connection and self.arduino_connection.is_open:
            self.arduino_connection.close()
            print("Arduino connection closed")

        if self.fc_connection:
            try:
                self.fc_connection.mav.request_data_stream_send(
                    self.fc_connection.target_system,
                    self.fc_connection.target_component,
                    mavutil.mavlink.MAV_DATA_STREAM_ALL,
                    0, 0
                )
            except:
                pass
            print("Flight Controller connection closed")

        if self.csv_file_handle:
            self.csv_file_handle.close()
            print(f"CSV file saved: {CSV_FILE}")
            self.convert_csv_to_excel()


# ---------------- MAIN ENTRY ----------------
def main():
    print("Thrust Measuring Device Control System")
    print("=" * 50)

    try:
        import pymavlink
        import serial
        import pandas
        import openpyxl
        print("All required libraries are installed.")
    except ImportError as e:
        print(f"Missing library: {e}")
        print("Run: pip install pymavlink pyserial pandas openpyxl")
        return False

    system = ThrustMeasurementSystem()
    try:
        success = system.start_measurement()
        return success
    except Exception as e:
        print(f"Error running system: {e}")
        return False


if __name__ == "__main__":
    success = main()
    if success:
        print("Measurement completed successfully.")
    else:
        print("Measurement failed.")
    sys.exit(0 if success else 1)
