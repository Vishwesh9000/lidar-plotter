import serial, time, math, atexit, signal, traceback
import multiprocessing as mp
from multiprocessing import shared_memory as mp_shared_memory
from multiprocessing.synchronize import Event, Lock
import numpy as np
# import pygame # Imported in main to prevent re-import in child process

type y_coord = float
type x_coord = float

WHITE = (255, 255, 255)
BLACK = (0,0,0)
GREEN = (0, 255, 0)
RED = (255, 0, 0)

BACKGROUND_COLOR = BLACK

SCALING_FACTOR = 0.1






screen = None

window_size = 800

grid_subdivisions = 100
grid_length_mm = 10_000 # mm


class RPLidar:
    # Only support for ONE instance right now
    # region: RPLIDAR Packet sytax:
    # 5 bytes
    # b[0]:
    #   b[0][0]: Start bit (1 if first reading after passing 0 degrees else 0
    #   b[0][1] != b[0][0]: Check bit
    #   b[0][2:]: Quality
    # b[1]:
    #   b[1][0] == 1 (Check bit)
    #   b[1][1:]: Angle lower 7 bits
    # b[2]:
    #   b[2][:]: Angle higher 8 bits
    # b[3]:
    #   b[3][:]: Distance lower 8 bits
    # b[4]:
    #   b[4][:]: Distance higher 8 bits
    #
    # Quality value: 0-63 (0 if  invalid reading/no return)
    # Angle value: transmitted as 1/64th degrees (max value: 360*64 - 1)
    # Distance value: transmitted as 1/4th mm's (0 if did not return/invalid reading) (Practical range: 50mm to 12,000mm)
    # endregion

    PORT = "COM15"
    BAUDRATE = 460800
    SHM_NAME = "LIDAR_DATA"
    BUFFER_SHAPE = (700, 3)
    BUFFER_SIZE: int = int(np.prod(BUFFER_SHAPE) * np.dtype(np.float32).itemsize)
    # head, tail, count, write_count (np.int64)
    METADATA_SIZE: int = 4 * np.dtype(np.int64).itemsize

    def __init__(self):
        self.shm: mp_shared_memory.SharedMemory | None = self.create_shared_memory(RPLidar.SHM_NAME, RPLidar.BUFFER_SIZE + RPLidar.METADATA_SIZE)

        # Stores: [0]: write_idx, [1]: tail_idx, [2]: count, [3]: write_count
        self.metadata: np.ndarray[tuple[int], np.dtype[np.int64]] = np.ndarray((4,), dtype=np.int64, buffer=self.shm.buf) # Requires Lock
        self.data: np.ndarray[tuple[int, int], np.dtype[np.float32]] = np.ndarray(RPLidar.BUFFER_SHAPE, dtype=np.float32, buffer=self.shm.buf, offset=RPLidar.METADATA_SIZE) # Requires Lock

        self.data.fill(0)

        self.lock = mp.Lock()
        self.shut_down_event = mp.Event()
        self.data_stream_active_event = mp.Event()

        self.proc = mp.Process(target=RPLidar.serial_reader, args=(self.shm.name, self.lock, self.shut_down_event, self.data_stream_active_event))
        self.proc.start()

        # Just in case, even though context manager handles it
        atexit.register(self.free_shared_memory)
    def __enter__(self):
        return self

    def __exit__(self, *args: object):
        self.stop_process()
        self.free_shared_memory()

    def create_shared_memory(self, name: str, size: int):
        try:
            shm = mp_shared_memory.SharedMemory(name=name, create=True, size=size)
        except FileExistsError:
            shm = mp_shared_memory.SharedMemory(name=name)
            shm.close()
            shm.unlink()
            shm = mp_shared_memory.SharedMemory(name=name, create=True, size=size)
        return shm

    @staticmethod
    def serial_reader(name: str, lock: Lock, shut_down_event: Event, data_stream_active_event: Event):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        parent = mp.parent_process()
        shm = mp_shared_memory.SharedMemory(name=name, create=False)

        # Stores: [0]: write_idx, [1]: tail_idx, [2]: count, [3]: write_count
        metadata: np.ndarray[tuple[int], np.dtype[np.int64]] = np.ndarray((4,), np.int64, buffer=shm.buf) # Requires Lock
        data: np.ndarray[tuple[int, int], np.dtype[np.float32]] = np.ndarray(RPLidar.BUFFER_SHAPE, np.float32, buffer=shm.buf, offset=RPLidar.METADATA_SIZE) # Requires Lock

        ser: serial.Serial | None = None
        last_angle: float | None = None

        incoming_bytes = bytearray()
        try: # Ensures clean shutdown if error occurs
            while not shut_down_event.is_set() and (parent is None or parent.is_alive()): # continously read serial
                if ser is None: # if serial is not connected
                    data_stream_active_event.clear()
                    try: # Try to reconnect and catch SerialException if failed
                        ser = serial.Serial(port=RPLidar.PORT, baudrate=RPLidar.BAUDRATE, timeout=0)

                        ser.write(b"\xA5\x25")
                        time.sleep(.2)
                        ser.reset_input_buffer()
                        ser.write(b"\xA5\x20")
                        time.sleep(0.1)
                        # Catch 7-byte descriptor on startup: "A5 5A 05 00 00 40 81"
                        # TODO: Ensure all startup bytes are caught by validating recieved bytes
                        ser.read(7)

                    except serial.SerialException:
                        print(f"Unable to connect to {RPLidar.PORT}. Retrying...")
                        RPLidar.close_serial(ser)
                        ser = None
                        time.sleep(2)
                        continue


                    incoming_bytes = bytearray()
                    b = bytes()
                    with lock:
                        metadata[ : 3] = 0

                    last_angle = None
                    data_stream_active_event.set()


                try:
                    b = ser.read(ser.in_waiting) # Read all data available (Chunking to improve speed)
                    # if len(b) > 2500:
                    #     print(f"Serial burst experienced: {len(b)} bytes ({len(b)//5} packets)")
                    # print(b)
                except serial.SerialException as e:
                    print("ERROR READING SERIAL:", e)
                    RPLidar.close_serial(ser)
                    ser = None
                    print("Serial port disconnected")

                    print("Attempting to reconnect...")
                    continue

                incoming_bytes += b
                batch: list[tuple[float, float, float]] = []
                batch_tail: int = 0
                batch_last_angle: float | None = None

                # TODO: Implement watchdog for silent or malfunctioning lidar
                byte_index = 0
                while byte_index + 5 <= len(incoming_bytes):
                    # Decode and validate packet
                    if (incoming_bytes[byte_index + 0] & 0x01) == ((incoming_bytes[byte_index + 0] >> 1) & 0x01):
                        byte_index += 1
                        print("Invalid Packet: Matching inverse start bits")
                        continue

                    if incoming_bytes[byte_index + 1] & 0x01 == 0:
                        byte_index += 1
                        print("Invalid Packet: Check bit invalid")
                        continue

                    quality = int(incoming_bytes[byte_index + 0] >> 2)

                    angle = float((incoming_bytes[byte_index + 1] >> 1) | (incoming_bytes[byte_index + 2] << 7)) / 64
                    if angle >= 360:
                        byte_index += 1
                        print(f"Invalid Packet: Angle ({angle:.3f}) >= 360 degrees")
                        continue

                    distance = float((incoming_bytes[byte_index + 3]) | (incoming_bytes[byte_index + 4] << 8))/4
                    if (distance < 30 or distance > 12_000) and distance != 0:
                        print(f"WARNING: Distance ({distance:.3f}) is out of expected range (30-12,000)")


                    if last_angle is None:
                        last_angle = angle
                    if batch_last_angle is None:
                        batch_last_angle = angle

                    if (angle-last_angle) % 360 > 355:
                        print("RPLidar experienced backward jitter. Skipping data point")
                        byte_index += 5
                        continue

                    # Chunk data in local buffer to avoid aquiring lock in a tight loop
                    batch.append((quality, angle, distance))
                    byte_index += 5


                    # Updates batch_tail to make sure batch[batch_tail:] holds close to 360 degrees | Checks if the angle at batch tail is in (last_angle, angle]
                    dist_to_tail = (batch[batch_tail][1] - batch_last_angle) % 360
                    angle_diff = (angle-batch_last_angle) % 360
                    while dist_to_tail <= angle_diff and dist_to_tail > 0: # > 0 check for keeping batch_tail the same during startup
                        batch_tail += 1
                        dist_to_tail = (batch[batch_tail][1] - batch_last_angle) % 360

                    last_angle = angle
                    batch_last_angle = angle

                if batch:
                    with lock:
                        if batch_tail != 0:
                            if len(batch)-batch_tail > data.shape[0]:
                                raise IndexError("RPLidar.serial_reader(): Too many points in 360 scan to write to buffer. Increase the size of shared memory")
                            data[ : len(batch)-batch_tail] = batch[batch_tail : ]

                            # Update write_idx
                            metadata[0] = len(batch)-batch_tail if len(batch) - batch_tail < data.shape[0] else 0
                            # Update read_idx
                            metadata[1] = 0
                            # Update count
                            metadata[2] = len(batch) - batch_tail
                            # Update write_count
                            metadata[3] += len(batch)

                        else:
                            # Check if buffer can hold updated points
                            #    Find points to delete
                            #    Find new size
                            # Add to buffer
                            valid_old_points = metadata[2]

                            # Find new read_idx
                            if metadata[2] == 0:
                                new_read_idx = metadata[1]
                            else:
                                # Find new_read_idx by looping back from write_idx until point of overlap with new data
                                new_read_idx = (metadata[0] - 1) % data.shape[0]
                                batch_start_angle = batch[0][1]
                                batch_end_angle = batch[-1][1]
                                batch_sweep = (batch_end_angle - batch_start_angle) % 360
                                valid_old_points = 1
                                while True:
                                    if (batch_start_angle - data[new_read_idx][1]) % 360 + batch_sweep >= 360:
                                        valid_old_points -= 1
                                        new_read_idx = (new_read_idx + 1) % data.shape[0]
                                        break
                                    if new_read_idx == metadata[1]:
                                        break

                                    new_read_idx = (new_read_idx - 1) % data.shape[0]
                                    valid_old_points += 1

                                # # Update metadata count to reflect removal of data points
                                # metadata[2] = valid_old_points

                            if valid_old_points + len(batch) > data.shape[0]:
                                # TODO: Handle better: Cut off old data to make it fit
                                raise IndexError("RPLidar.serial_reader: Amount of data in 360 scan too large for buffer. Increase shared memory")

                            if metadata[0] + len(batch) > data.shape[0]:
                                # Split write between end and beginning of buffer
                                data[metadata[0] : ] = batch[ : data.shape[0] - metadata[0]]
                                data[ : len(batch) - data.shape[0] + metadata[0]] = batch[data.shape[0] - metadata[0] : ]
                            else:
                                # Can fit all new data before hitting end of buffer
                                data[metadata[0] : metadata[0] + len(batch)] = batch

                            metadata[0] = (metadata[0] + len(batch)) % data.shape[0]
                            metadata[1] = new_read_idx
                            metadata[2] = valid_old_points + len(batch)
                            metadata[3] += len(batch)

                del incoming_bytes[:byte_index]
                time.sleep(0.01)
        except Exception as e:
            print("UNEXPECTED ERROR:", e)
            traceback.print_exc()
        finally:
            print("Process shutting down...")
            RPLidar.close_serial(ser)
            data_stream_active_event.clear()
            shm.close()
            print("Process gracefully ended")

    @staticmethod
    def close_serial(ser: serial.Serial | None):
        if ser is not None and ser.is_open:
            ser.write(b"\xA5\x25")
            print("Stopped the LIDAR")
            time.sleep(0.1)
            ser.close()

    def is_active(self):
        return self.data_stream_active_event.is_set()

    def get_all_data(self):
        """Returns the most recent 360-degree scan of points (chronological order; arbitrary start angle)"""
        with self.lock:
            _ , read_idx, count, _ = map(int, self.metadata)
            return_idx = (read_idx + np.arange(count)) % RPLidar.BUFFER_SHAPE[0]

            return self.data[return_idx] # Indexing with list causes auto copy

    def get_unseen_data(self) -> tuple[np.ndarray[tuple[int, int], np.dtype[np.float32]], int]:
        """Returns the most recent points that haven't been sent before from this function (up to 360 degrees) (chronological order; arbitrary start angle)"""

        # TODO: Change for support with multiple consumers
        if not hasattr(self, "cursor"):
            self.cursor = 0
        with self.lock:
            write_idx, _ , count, write_count = map(int, self.metadata)
            send_length = min(count, write_count-self.cursor)
            return_idx = (write_idx - np.arange(send_length, 0, -1)) % RPLidar.BUFFER_SHAPE[0]
            missed = write_count - self.cursor - send_length
            self.cursor = write_count
            # Indexing with list causes auto copy
            return self.data[return_idx], missed

    def free_shared_memory(self):
        if self.shm is not None:
            self.shm.close()
            self.shm.unlink()
            self.shm = None
            print("Freed shared memory")

    def stop_process(self):
        print("Stopping lidar monitoring...")
        self.shut_down_event.set()

        print("Waiting for process to stop")
        self.proc.join(timeout=2)

        if self.proc.is_alive():
            self.proc.terminate()
            self.proc.join()
            print("Process didn't respond. Process forcefully shut down")

def main(lidar: RPLidar):
    start_time = time.time()
    import pygame
    pygame.init()
    screen = pygame.display.set_mode((window_size, window_size), pygame.SCALED)
    pygame.display.set_caption("LIDAR C1 Stream Viewer")
    clock = pygame.time.Clock()
    pygame.draw.circle(screen, RED, (window_size/2, window_size/2), 5)

    grid: np.ndarray[tuple[int, int], np.dtype[np.float32]] = np.zeros((grid_subdivisions, grid_subdivisions), np.float32) # [y, x] ordering; top left is [0,0]; values: 0-1
    rgba: np.ndarray[tuple[int, int, int], np.dtype[np.uint8]] = np.zeros((grid_subdivisions, grid_subdivisions, 4), np.uint8)

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
        screen.fill(BACKGROUND_COLOR)
        data, missed = lidar.get_unseen_data()
        # if missed:
        #     print(f"Missed Points: {missed} at time {time.time()-start_time:.2f}s")

        for quality, angle, distance in data:
            quality, angle, distance = float(quality), float(angle), float(distance)
            if distance == 0 or quality == 0:
                continue

            x = math.cos(math.radians(90-angle))*distance
            y = -math.sin(math.radians(90-angle))*distance # y axis points downward

            points = raycast((y, x), grid_length_mm/2)
            update_grid_from_raycast(points, (y,x), grid)

            # i_x: int = math.floor(x*grid_subdivisions/grid_length_mm + grid_subdivisions/2)
            # i_y: int = math.floor(y*grid_subdivisions/grid_length_mm + grid_subdivisions/2)
            # if i_x in range(grid_subdivisions) and i_y in range(grid_subdivisions):
            #     grid[i_y, i_x] = 1

        rgba[:,:,:3] = ( (1-(1/(1+np.exp(grid[:,:,None])))) * 255 ).astype(np.uint8)
        rgba[:,:,3] = 255
        grid_surface = pygame.image.frombuffer(rgba.tobytes(), (grid_subdivisions, grid_subdivisions), "RGBA")
        pygame.transform.scale(grid_surface, (window_size, window_size), screen)
        pygame.draw.circle(screen, RED, (window_size/2, window_size/2), 5)


        pygame.display.flip()
        dt = clock.tick(60) / 1000


def raycast(end_point: tuple[y_coord, x_coord], grid_max_abs_value: float) -> list[list[float]]:
    points: list[list[float]] = []
    larger_val = max(abs(v) for v in end_point)
    is_horizontal = larger_val == abs(end_point[1])

    if larger_val == 0:
        return []

    if is_horizontal:
        cur_x = grid_length_mm/grid_subdivisions / 2
        cur_x *= -1 if end_point[1] < 0 else 1
        cur_y = cur_x/end_point[1] * end_point[0]
    else:
        cur_y = grid_length_mm/grid_subdivisions / 2
        cur_y *= -1 if end_point[0] < 0 else 1
        cur_x = cur_y/end_point[0] * end_point[1]


    points.append([cur_y, cur_x])

    x_step = end_point[1]/larger_val * (grid_length_mm/grid_subdivisions)
    y_step = end_point[0]/larger_val * (grid_length_mm/grid_subdivisions)

    while True:
        cur_x += x_step
        cur_y += y_step

        if abs(cur_x) >= grid_max_abs_value or abs(cur_y) >= grid_max_abs_value:
            break

        points.append([cur_y, cur_x])

    return points

# Points should be in format [[y,x], ...] and y should point downward
def update_grid_from_raycast(points: list[list[float]], end_point: tuple[y_coord, x_coord], log_odds_grid: np.ndarray[tuple[int, int], np.dtype[np.float32]]):
    UPDATE_IF_HIT = 0.85
    UPDATE_IF_CLEAR = 0.4 # Subtract
    UPDATE_IF_UNCLEAR = 0.90 # Multiply (fades to 0/unclear))
    MAX_LOG_ODDS = 3.5
    MIN_LOG_ODDS = -2.0

    reached_obstacle = False
    for point in points:
        x_index = math.floor((point[1]/grid_length_mm + .5) * grid_subdivisions)
        y_index = math.floor((point[0]/grid_length_mm + .5) * grid_subdivisions)

        if x_index not in range(grid_subdivisions) or y_index not in range(grid_subdivisions):
            raise IndexError(f"Indices [{x_index}, {y_index}] are out of range [0,{grid_subdivisions})")

        # Register clear area
        if abs(point[1]) < abs(end_point[1]) or abs(point[0]) < abs(end_point[0]):
            log_odds_grid[y_index, x_index] = max(log_odds_grid[y_index, x_index] - UPDATE_IF_CLEAR, MIN_LOG_ODDS)

        # Area at or beyond obstacle
        else:
            if not reached_obstacle:
                reached_obstacle = True
                log_odds_grid[y_index, x_index] = min(log_odds_grid[y_index, x_index] + UPDATE_IF_HIT, MAX_LOG_ODDS)
            else:
                log_odds_grid[y_index, x_index] = log_odds_grid[y_index, x_index] * UPDATE_IF_UNCLEAR




if __name__ == "__main__":
    with RPLidar() as lidar:
        try:
            main(lidar)
        except KeyboardInterrupt:
            print("KeyboardInterrupt intercepted. Shutting down program")