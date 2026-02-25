"""@file flysky_transmitter.py
@brief FlySky iBUS Transmitter Emulator GUI application.

@details
Emulates a FlySky transmitter by sending iBUS protocol frames over a UART Tx
line connected to a FlySky receiver's iBUS servo port via a COM/serial port.

iBUS Protocol (servo/channel data):
- 32 bytes total per frame
- Byte 0: 0x20 (length)
- Byte 1: 0x40 (command: channel data)
- Bytes 2-29: 14 channels, 2 bytes each (little-endian), values 1000-2000
- Bytes 30-31: checksum (0xFFFF - sum of bytes 0..29), little-endian

Sent at ~115200 baud, frames every ~7ms (approx 140Hz).

@pre pyserial must be installed (`pip install pyserial`).
@pre tkinter must be available (included with standard Python).

@author Claude (Anthropic)
@date 2026
"""

import tkinter as tk
from tkinter import ttk
import struct
import threading
import time
import sys

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("pyserial is required. Install with: pip install pyserial")
    sys.exit(1)


## @name iBUS Protocol Constants
## @{

## @brief iBUS frame length byte (32 bytes total).
IBUS_LENGTH = 0x20

## @brief iBUS command byte for channel data.
IBUS_COMMAND = 0x40

## @brief Total number of channels in an iBUS frame.
IBUS_NUM_CHANNELS = 14

## @brief Total iBUS frame size in bytes.
IBUS_FRAME_SIZE = 32

## @brief iBUS serial baud rate.
IBUS_BAUD = 115200

## @}

## @name Channel Value Constants
## @{

## @brief Minimum channel value (microseconds).
CH_MIN = 1000

## @brief Maximum channel value (microseconds).
CH_MAX = 2000

## @brief Center/neutral channel value (microseconds).
CH_MID = 1500

## @}

## @brief Frame transmission interval in seconds (~7ms for iBUS, ~140Hz).
FRAME_INTERVAL = 0.007


def build_ibus_frame(channels):
    """@brief Build a 32-byte iBUS servo frame from channel values.

    @details
    Constructs a complete iBUS frame with header, channel data, and checksum.
    Channels are clamped to the range [CH_MIN, CH_MAX]. If fewer than
    IBUS_NUM_CHANNELS values are provided, remaining channels default to
    CH_MID (1500).

    @param[in] channels List of integer channel values (up to 14). Each value
                        represents a servo position in microseconds (1000-2000).

    @return bytes A 32-byte iBUS frame ready for serial transmission.

    @note The checksum is computed as 0xFFFF minus the sum of all preceding
          bytes, stored as a 16-bit little-endian value.

    @par Example
    @code
    frame = build_ibus_frame([1500, 1500, 1000, 1500])
    serial_port.write(frame)
    @endcode
    """
    ## Pad to 14 channels with center value, then truncate to exactly 14.
    ch = list(channels) + [CH_MID] * (IBUS_NUM_CHANNELS - len(channels))
    ch = ch[:IBUS_NUM_CHANNELS]

    ## Build header: [length, command].
    data = bytearray([IBUS_LENGTH, IBUS_COMMAND])

    ## Append channel data as little-endian uint16 values.
    for val in ch:
        val = max(CH_MIN, min(CH_MAX, int(val)))
        data += struct.pack('<H', val)

    ## Compute checksum: 0xFFFF - sum of all preceding bytes, masked to 16 bits.
    checksum = 0xFFFF - sum(data)
    checksum &= 0xFFFF
    data += struct.pack('<H', checksum)

    return bytes(data)


class FlySkyTransmitterGUI:
    """@brief Main GUI class for the FlySky iBUS Transmitter Emulator.

    @details
    Provides a tkinter-based graphical interface with:
    - COM port selection and serial connection management
    - Dual joystick sliders (4 primary channels) mimicking a standard RC transmitter
    - Auxiliary channel sliders (CH5-CH10)
    - Real-time iBUS frame monitor showing hex output and transmission rate

    The left stick controls CH3 (Throttle) and CH4 (Yaw).
    The right stick controls CH1 (Aileron) and CH2 (Elevator).

    @note Transmission runs on a separate daemon thread to avoid blocking the GUI.
    @note Channel mapping follows standard FlySky AETR convention.
    """

    def __init__(self, root):
        """@brief Initialize the FlySky Transmitter GUI.

        @details
        Sets up the main window, initializes channel variables to center
        positions, builds all GUI widgets, and populates the COM port list.

        @param[in] root The tkinter root window (tk.Tk instance).
        """
        ## @brief Reference to the tkinter root window.
        self.root = root
        self.root.title("FlySky iBUS Transmitter Emulator")
        self.root.resizable(False, False)

        ## @brief Active serial port connection, or None if disconnected.
        self.serial_port = None

        ## @brief Flag indicating whether iBUS frames are being transmitted.
        self.transmitting = False

        ## @brief Reference to the transmission background thread.
        self.tx_thread = None

        ## @brief List of 14 tk.IntVar holding current channel values (1000-2000).
        self.channels = [tk.IntVar(value=CH_MID) for _ in range(IBUS_NUM_CHANNELS)]

        self._build_gui()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_gui(self):
        """@brief Construct all GUI widgets and layout.

        @details
        Creates the following frames and widgets:
        - Connection frame: COM port combo box, Refresh, Connect, Start Tx
          buttons, and status label.
        - Left stick frame: CH3 (Throttle) vertical slider and CH4 (Yaw)
          horizontal slider with a Center Yaw button.
        - Right stick frame: CH1 (Aileron) horizontal slider and CH2 (Elevator)
          vertical slider with a Center Stick button.
        - Auxiliary channels frame: Horizontal sliders for CH5 through CH10.
        - iBUS Frame Monitor: Hex display of the last transmitted frame and
          current transmission rate in Hz.
        """
        # ---- Connection Frame ----
        conn_frame = ttk.LabelFrame(self.root, text="Connection", padding=10)
        conn_frame.grid(row=0, column=0, columnspan=2, padx=10, pady=(10, 5), sticky="ew")

        ttk.Label(conn_frame, text="COM Port:").grid(row=0, column=0, padx=(0, 5))

        ## @brief Combobox for selecting available COM ports.
        self.port_combo = ttk.Combobox(conn_frame, state="readonly", width=20)
        self.port_combo.grid(row=0, column=1, padx=(0, 5))

        ## @brief Button to refresh the available COM port list.
        self.refresh_btn = ttk.Button(conn_frame, text="Refresh", command=self.refresh_ports)
        self.refresh_btn.grid(row=0, column=2, padx=(0, 5))

        ## @brief Button to connect/disconnect the serial port.
        self.connect_btn = ttk.Button(conn_frame, text="Connect", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=3, padx=(0, 5))

        ## @brief Button to start/stop iBUS frame transmission.
        self.tx_btn = ttk.Button(conn_frame, text="Start Tx", command=self.toggle_transmit, state="disabled")
        self.tx_btn.grid(row=0, column=4, padx=(0, 5))

        ## @brief Label displaying current connection status.
        self.status_label = ttk.Label(conn_frame, text="Disconnected", foreground="red")
        self.status_label.grid(row=0, column=5, padx=(10, 0))

        # ---- Joystick Frame (Left) ----
        left_frame = ttk.LabelFrame(self.root, text="Left Stick (CH3 Throttle / CH4 Yaw)", padding=10)
        left_frame.grid(row=1, column=0, padx=10, pady=5, sticky="nsew")

        ttk.Label(left_frame, text="CH4 Yaw (Left/Right)").pack()

        ## @brief Horizontal slider for CH4 (Yaw).
        self.ch4_slider = ttk.Scale(left_frame, from_=CH_MIN, to=CH_MAX,
                                     orient="horizontal", length=250,
                                     variable=self.channels[3],
                                     command=lambda v: self._update_label(3))
        self.ch4_slider.pack(pady=(0, 5))

        ## @brief Value label for CH4 (Yaw).
        self.ch4_label = ttk.Label(left_frame, text=str(CH_MID))
        self.ch4_label.pack()

        ttk.Label(left_frame, text="CH3 Throttle (Up/Down)").pack(pady=(10, 0))
        throttle_frame = tk.Frame(left_frame)
        throttle_frame.pack()
        ttk.Label(throttle_frame, text="2000").pack(side="top")

        ## @brief Vertical slider for CH3 (Throttle).
        self.ch3_slider = ttk.Scale(throttle_frame, from_=CH_MAX, to=CH_MIN,
                                     orient="vertical", length=200,
                                     variable=self.channels[2],
                                     command=lambda v: self._update_label(2))
        self.ch3_slider.pack()
        ttk.Label(throttle_frame, text="1000").pack(side="bottom")

        ## @brief Value label for CH3 (Throttle).
        self.ch3_label = ttk.Label(left_frame, text=str(CH_MID))
        self.ch3_label.pack()

        ttk.Button(left_frame, text="Center Yaw", command=lambda: self._center(3)).pack(pady=5)

        # ---- Joystick Frame (Right) ----
        right_frame = ttk.LabelFrame(self.root, text="Right Stick (CH2 Elevator / CH1 Aileron)", padding=10)
        right_frame.grid(row=1, column=1, padx=10, pady=5, sticky="nsew")

        ttk.Label(right_frame, text="CH1 Aileron (Left/Right)").pack()

        ## @brief Horizontal slider for CH1 (Aileron).
        self.ch1_slider = ttk.Scale(right_frame, from_=CH_MIN, to=CH_MAX,
                                     orient="horizontal", length=250,
                                     variable=self.channels[0],
                                     command=lambda v: self._update_label(0))
        self.ch1_slider.pack(pady=(0, 5))

        ## @brief Value label for CH1 (Aileron).
        self.ch1_label = ttk.Label(right_frame, text=str(CH_MID))
        self.ch1_label.pack()

        ttk.Label(right_frame, text="CH2 Elevator (Up/Down)").pack(pady=(10, 0))
        elev_frame = tk.Frame(right_frame)
        elev_frame.pack()
        ttk.Label(elev_frame, text="2000").pack(side="top")

        ## @brief Vertical slider for CH2 (Elevator).
        self.ch2_slider = ttk.Scale(elev_frame, from_=CH_MAX, to=CH_MIN,
                                     orient="vertical", length=200,
                                     variable=self.channels[1],
                                     command=lambda v: self._update_label(1))
        self.ch2_slider.pack()
        ttk.Label(elev_frame, text="1000").pack(side="bottom")

        ## @brief Value label for CH2 (Elevator).
        self.ch2_label = ttk.Label(right_frame, text=str(CH_MID))
        self.ch2_label.pack()

        ttk.Button(right_frame, text="Center Stick",
                   command=lambda: [self._center(0), self._center(1)]).pack(pady=5)

        # ---- Aux Channels ----
        aux_frame = ttk.LabelFrame(self.root, text="Auxiliary Channels (CH5-CH10)", padding=10)
        aux_frame.grid(row=2, column=0, columnspan=2, padx=10, pady=5, sticky="ew")

        ## @brief Dictionary mapping channel index to its auxiliary value label widget.
        self.aux_labels = {}
        for i in range(4, 10):  # CH5-CH10
            ch_num = i + 1
            row_idx = i - 4
            ttk.Label(aux_frame, text=f"CH{ch_num}:").grid(row=row_idx, column=0, padx=(0, 5), sticky="e")
            slider = ttk.Scale(aux_frame, from_=CH_MIN, to=CH_MAX,
                               orient="horizontal", length=400,
                               variable=self.channels[i],
                               command=lambda v, idx=i: self._update_aux_label(idx))
            slider.grid(row=row_idx, column=1, padx=5, pady=2)
            lbl = ttk.Label(aux_frame, text=str(CH_MID), width=5)
            lbl.grid(row=row_idx, column=2, padx=5)
            self.aux_labels[i] = lbl

        # ---- Info Frame ----
        info_frame = ttk.LabelFrame(self.root, text="iBUS Frame Monitor", padding=10)
        info_frame.grid(row=3, column=0, columnspan=2, padx=10, pady=(5, 10), sticky="ew")

        ## @brief Text widget displaying the last transmitted iBUS frame in hex.
        self.frame_display = tk.Text(info_frame, height=3, width=70, state="disabled",
                                     font=("Courier", 9), bg="#1e1e1e", fg="#00ff00")
        self.frame_display.pack(fill="x")

        ## @brief Label displaying the current transmission rate in Hz.
        self.fps_label = ttk.Label(info_frame, text="Tx Rate: -- Hz")
        self.fps_label.pack(anchor="w", pady=(5, 0))

    def _update_label(self, ch_idx):
        """@brief Update the displayed value label for a primary channel slider.

        @param[in] ch_idx Zero-based channel index (0=CH1, 1=CH2, 2=CH3, 3=CH4).
        """
        val = self.channels[ch_idx].get()
        label_map = {0: self.ch1_label, 1: self.ch2_label, 2: self.ch3_label, 3: self.ch4_label}
        if ch_idx in label_map:
            label_map[ch_idx].config(text=str(val))

    def _update_aux_label(self, ch_idx):
        """@brief Update the displayed value label for an auxiliary channel slider.

        @param[in] ch_idx Zero-based channel index (4=CH5, 5=CH6, ..., 9=CH10).
        """
        if ch_idx in self.aux_labels:
            self.aux_labels[ch_idx].config(text=str(self.channels[ch_idx].get()))

    def _center(self, ch_idx):
        """@brief Reset a channel to its center value (CH_MID = 1500).

        @param[in] ch_idx Zero-based channel index to center.
        """
        self.channels[ch_idx].set(CH_MID)
        self._update_label(ch_idx)

    def refresh_ports(self):
        """@brief Scan and populate the COM port dropdown with available serial ports.

        @details
        Uses pyserial's list_ports utility to enumerate available COM ports.
        Each entry displays the device name and description. If ports are found,
        the first one is selected by default.
        """
        ports = serial.tools.list_ports.comports()
        port_list = [f"{p.device} - {p.description}" for p in ports]
        self.port_combo['values'] = port_list
        if port_list:
            self.port_combo.current(0)

    def toggle_connection(self):
        """@brief Toggle the serial port connection state.

        @details
        If currently connected, disconnects. Otherwise, attempts to connect
        to the selected COM port.
        """
        if self.serial_port and self.serial_port.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        """@brief Open a serial connection to the selected COM port.

        @details
        Parses the port name from the combo box selection, opens the serial
        port at IBUS_BAUD (115200), and updates the GUI state accordingly.
        On failure, displays the error in the status label.

        @post On success, self.serial_port is set and the Tx button is enabled.
        """
        selection = self.port_combo.get()
        if not selection:
            return
        port_name = selection.split(" - ")[0].strip()
        try:
            self.serial_port = serial.Serial(port_name, IBUS_BAUD, timeout=0.01)
            self.status_label.config(text=f"Connected: {port_name}", foreground="green")
            self.connect_btn.config(text="Disconnect")
            self.tx_btn.config(state="normal")
        except serial.SerialException as e:
            self.status_label.config(text=f"Error: {e}", foreground="red")

    def disconnect(self):
        """@brief Close the serial connection and reset GUI state.

        @details
        Stops any active transmission, closes the serial port, and resets
        all connection-related GUI elements to their default state.

        @post self.serial_port is set to None. Tx button is disabled.
        """
        self.stop_transmit()
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.serial_port = None
        self.status_label.config(text="Disconnected", foreground="red")
        self.connect_btn.config(text="Connect")
        self.tx_btn.config(state="disabled")

    def toggle_transmit(self):
        """@brief Toggle iBUS frame transmission on or off.

        @details
        If currently transmitting, stops transmission. Otherwise, starts
        transmitting iBUS frames on the connected serial port.
        """
        if self.transmitting:
            self.stop_transmit()
        else:
            self.start_transmit()

    def start_transmit(self):
        """@brief Begin transmitting iBUS frames on the serial port.

        @details
        Launches a background daemon thread that continuously builds and
        sends iBUS frames at approximately FRAME_INTERVAL (7ms) intervals.

        @pre self.serial_port must be open and valid.
        @post self.transmitting is set to True. A daemon thread is started.
        """
        if not self.serial_port or not self.serial_port.is_open:
            return
        self.transmitting = True
        self.tx_btn.config(text="Stop Tx")
        self.tx_thread = threading.Thread(target=self._tx_loop, daemon=True)
        self.tx_thread.start()

    def stop_transmit(self):
        """@brief Stop iBUS frame transmission.

        @details
        Sets the transmitting flag to False, which causes the background
        transmission thread to exit its loop on the next iteration.

        @post self.transmitting is set to False. Tx button text resets.
        """
        self.transmitting = False
        self.tx_btn.config(text="Start Tx")

    def _tx_loop(self):
        """@brief Background thread loop for continuous iBUS frame transmission.

        @details
        Reads current channel values from the GUI sliders, builds an iBUS frame
        via build_ibus_frame(), and writes it to the serial port. The frame
        monitor display is updated approximately every 100ms (~10Hz) to avoid
        overwhelming the GUI thread.

        If a serial error occurs, the connection is automatically closed via
        disconnect() scheduled on the main thread.

        @warning This method runs on a background thread. GUI updates are
                 marshalled to the main thread via root.after().

        @see build_ibus_frame()
        @see _update_monitor()
        """
        frame_count = 0
        t_start = time.perf_counter()

        while self.transmitting:
            try:
                ch_values = [self.channels[i].get() for i in range(IBUS_NUM_CHANNELS)]
                frame = build_ibus_frame(ch_values)
                self.serial_port.write(frame)
                frame_count += 1

                ## Update display periodically (~10 Hz GUI update).
                elapsed = time.perf_counter() - t_start
                if elapsed >= 0.1:
                    hz = frame_count / elapsed
                    hex_str = frame.hex(' ')
                    self.root.after(0, self._update_monitor, hex_str, hz)
                    frame_count = 0
                    t_start = time.perf_counter()

                time.sleep(FRAME_INTERVAL)

            except (serial.SerialException, OSError):
                self.root.after(0, self.disconnect)
                break

    def _update_monitor(self, hex_str, hz):
        """@brief Update the iBUS frame monitor display.

        @details
        Refreshes the hex frame display text widget and the transmission
        rate label. This method must be called from the main GUI thread.

        @param[in] hex_str Hex string representation of the last transmitted
                           iBUS frame (space-separated bytes).
        @param[in] hz      Current transmission rate in frames per second.
        """
        self.frame_display.config(state="normal")
        self.frame_display.delete("1.0", "end")
        self.frame_display.insert("1.0", hex_str)
        self.frame_display.config(state="disabled")
        self.fps_label.config(text=f"Tx Rate: {hz:.1f} Hz")

    def on_close(self):
        """@brief Handle application window close event.

        @details
        Stops any active transmission, closes the serial port if open,
        and destroys the tkinter root window.

        @post The application is fully terminated.
        """
        self.transmitting = False
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.root.destroy()


if __name__ == "__main__":
    ## @brief Application entry point.
    ## @details Creates the tkinter root window and starts the GUI main loop.
    root = tk.Tk()
    app = FlySkyTransmitterGUI(root)
    root.mainloop()
