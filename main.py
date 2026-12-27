import time, math
import numpy as np
# import pygame # Imported in main to prevent re-import in child process
from rplidar import RPLidar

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