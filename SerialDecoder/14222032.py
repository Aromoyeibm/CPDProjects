#Start of skeleton code
#Q1 Answer: 604
#Q2 Answer: 13
#Q3 Answer: 2017-11-14 UTC

import csv
from datetime import datetime, timezone
from typing import Dict


INPUT_BIN = "binaryFileC_9.bin"  
OUTPUT_CSV = "14222032.csv"  # My Student ID 



# Protocol Constants (Given in brief) 
FRAME_LEN = 26
STX = ord("~")   # 7E in hex_start marker 
PTX = ord("P")   # 80 in hex_payload marker
TTX = ord("T")   # 84 in hex_timing marker

"""
Decoding method:
The code read the binary file one byte at a time.
To find frame boundaries, I use a state machine:
- First the code scan until it see '~' then the next byte must also be '~', which indicate the start of frame.
- After '~~' the next 24 bytes were collected to make a full 26-byte frame.
- Then, the fixed marker bytes ('P' at byte 8 and 'T' at byte 17) were checked and the checksum computed
  from bytes 1-25 to compare with byte 26.
- If either the markers or checksum were wrong, the frame was marked as corrupt.
- For Q3, the first valid timestamp which is non-zero and from a non-corrupt frame was converted to a calendar date in UTC.
- The decoded values and validation results were stored in a dictionary for each frame, and all frames, including corrupt ones were written to a CSV file.
- The code continued until the end of the file, at which any incomplete frame was ignored.
- The final counts of complete frames, corrupt frames, and the first valid timestamp date were printed at the end.
"""


def temp_lookup(byte_val: int) -> float: # parameter expects integer and returns a float
    """
    This function maps 0xA0 ... 0xDF to 30.0 .... 36.3 in 0.1 steps, else 0.0. 
    According to the temperature lookup table
    """    
    if 0xA0 <= byte_val <= 0xDF:
        return 30.0 + (byte_val - 0xA0) * 0.1
    return 0.0


def compute_checksum(frame25: bytes) -> int:
    """
    This function computes checksum from bytes 0..24 (25 bytes) excluding checksum (26th byte):
    expected = 255 - (sum(frame25) % 256)
    """
    return 255 - (sum(frame25) % 256)  # Algorithm from brief; returns an integer 0-255


def decode_frame(frame: bytes) -> Dict:
    """
    This function decodes a 26-byte frame into fields
    Returns dict with decoded values + validation results.
    """
    # Basic structural checks according to protocol table, indexing starts from 0;
    # This makes the byte counting 0 to 25 for the 26 bytes of the frame.
    stx1, stx2 = frame[0], frame[1]
    ptx = frame[7]
    ttx = frame[16]

    sys_id = frame[2]
    dest_id = frame[3]
    comp_id = frame[4]
    seq = frame[5]
    msg_type = frame[6]

    # RPM (bytes 9-10 in brief is indices 8-9 here), unsigned 16, MSB then LSB, big endian
    rpm = int.from_bytes(frame[8:10], byteorder="big", signed=False)

    # Voltage (bytes 11-12 in brief is indices 10-11 here), unsigned 16, MSB then LSB
    vlt = int.from_bytes(frame[10:12], byteorder="big", signed=False)

    # Current (bytes 13-14 in brief is indices 12-13 here), signed 16, LSB then MSB, little endian    
    crt = int.from_bytes(frame[12:14], byteorder="little", signed=True)

    mos_tmp_raw = frame[14]  # byte 15 in brief, MOSFET temperature raw byte
    cap_tmp_raw = frame[15]  # byte 16 in brief, Capacitor temperature raw byte
    mos_tmp = temp_lookup(mos_tmp_raw) # pass the two raw bytes through lookup function to get temperature in Celsius
    cap_tmp = temp_lookup(cap_tmp_raw)

    # Timestamp (bytes 18-25 in brief is indices 17-24 here), 64-bit unsigned, MSB  then LSB, big endian
    timestamp_us = int.from_bytes(frame[17:25], byteorder="big", signed=False)

    checksum_stored = frame[25]
    checksum_calc = compute_checksum(frame[0:25])

    markers_ok = (stx1 == STX and stx2 == STX and ptx == PTX and ttx == TTX) # To check the fixed marker bytes are correct, else corrupt frame
    checksum_ok = (checksum_calc == checksum_stored) # To check if the checksum matches, else corrupt frame

    is_corrupt = (not markers_ok) or (not checksum_ok) # Frame is corrupt if either the markers are wrong or the checksum doesn't match

    return {
        "stx": "~~",
        "sys_id": sys_id,
        "dest_id": dest_id,
        "comp_id": comp_id,
        "seq": seq,
        "type": msg_type,
        "ptx": "P" if ptx == PTX else chr(ptx) if 32 <= ptx <= 126 else f"0x{ptx:02X}", #32-126 are printable ASCII, else show hex
        "rpm": rpm,
        "vlt": vlt,
        "crt": crt,
        "mos_tmp": mos_tmp,
        "cap_tmp": cap_tmp,
        "ttx": "T" if ttx == TTX else chr(ttx) if 32 <= ttx <= 126 else f"0x{ttx:02X}", #32-126 are printable ASCII, else show hex
        "timestamp_us": timestamp_us,
        "checksum": checksum_stored,
        "checksum_calc": checksum_calc,
        "markers_ok": markers_ok,
        "checksum_ok": checksum_ok,
        "is_corrupt": is_corrupt,
    } # All stored in a dictionary


def timestamp_to_calendar_date_utc(timestamp_us: int) -> str:
    """
    This function converts unix microseconds to YYYY-MM-DD in UTC
    """
    dt = datetime.fromtimestamp(timestamp_us / 1_000_000, tz=timezone.utc)
    return dt.strftime("%Y-%m-%d")


def main() -> None:
    # This is for Q1, Q2, Q3 counters
    complete_frames = 0
    corrupt_frames = 0
    first_date = None  # calendar date of messages, using the first valid timestamp found in the frames; None if no valid timestamp found

    
    # Output setup for .CSV file (still output corrupt frames)    
    csv_f = open(OUTPUT_CSV, "w", newline="", encoding="utf-8")
    csv_writer = csv.writer(csv_f)

    # .CSV header according to the example output order
    csv_header = [
        "STX", "SYS_ID", "DEST_ID", "COMP_ID", "SEQ", "TYPE",
        "PTX", "RPM", "VLT", "CRT", "MOS_TMP_C", "CAP_TMP_C",
        "TTX", "TIMESTAMP_US", "CHKSUM"
    ]
    #csv_writer.writerow(csv_header)

   
    input_file = open(INPUT_BIN, "rb")

    # State machine buffers
    state = "SEARCH_STX1"
    frame_buf = bytearray()

    byte = input_file.read(1)
    while byte:
        b = byte[0]
        
        print("Byte value is (hexidecimal): " + str(byte))
        print("Byte value is (decimal): " + str(int.from_bytes(byte)))

        if state == "SEARCH_STX1":
            if b == STX:
                frame_buf = bytearray([b])
                state = "SEARCH_STX2"
            # else keep searching

        elif state == "SEARCH_STX2":
            if b == STX:
                frame_buf.append(b)  # now have '~~'
                state = "COLLECT_REST" # move to collect the rest of the frame
            else:
                # false start; if current byte is '~' it could be start again
                if b == STX:
                    frame_buf = bytearray([b])
                    state = "SEARCH_STX2"
                else:
                    state = "SEARCH_STX1"
                    frame_buf = bytearray()

        elif state == "COLLECT_REST":
            frame_buf.append(b)
            if len(frame_buf) == FRAME_LEN:
                #  complete 26-byte frame
                complete_frames += 1

                decoded = decode_frame(bytes(frame_buf))
                if decoded["is_corrupt"]:
                    corrupt_frames += 1

                # Calendar date from first non-zero timestamp for Q3
                if first_date is None and decoded["timestamp_us"] > 0:
                    first_date = timestamp_to_calendar_date_utc(decoded["timestamp_us"])

                # Write row, incluing corrupt frames
                row = [
                    decoded["stx"],
                    decoded["sys_id"],
                    decoded["dest_id"],
                    decoded["comp_id"],
                    decoded["seq"],
                    decoded["type"],
                    decoded["ptx"],
                    decoded["rpm"],
                    decoded["vlt"],
                    decoded["crt"],
                    decoded["mos_tmp"],
                    decoded["cap_tmp"],
                    decoded["ttx"],
                    decoded["timestamp_us"],
                    decoded["checksum"]
                ]
                csv_f.write(",".join(map(str, row)) + ",\n")
               

                # Reset to search for next frame
                state = "SEARCH_STX1"
                frame_buf = bytearray()

        # Get the next byte from the file and repeat
        byte = input_file.read(1)

    
    print("End of file reached")
    input_file.close()

    # Close .csv
    csv_f.close()

    
    q3 = first_date if first_date is not None else "UNKNOWN - no valid timestamp found"
    # Final output of answers to Additional questions
    print("\n Additional questions answers:")
    print(f"Q1 Answer (complete frames): {complete_frames}")
    print(f"Q2 Answer (corrupt frames): {corrupt_frames}")
    print(f"Q3 Answer (date in UTC): {q3}")
    print(f"\nWrote: {OUTPUT_CSV}")


if __name__ == "__main__":
    main()
