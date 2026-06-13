#!/usr/bin/env python3
import os
import sys

def read_pgm(filename):
    """Reads a P5 (binary) or P2 (ASCII) PGM file."""
    with open(filename, 'rb') as f:
        header = f.readline().decode().strip()
        if header not in ('P2', 'P5'):
            raise ValueError("Only P2 (ASCII) and P5 (binary) PGM files are supported")
        
        # Skip comments
        line = f.readline().decode().strip()
        while line.startswith('#'):
            line = f.readline().decode().strip()
        
        width, height = map(int, line.split())
        max_val = int(f.readline().decode().strip())
        
        if header == 'P5':
            data = bytearray(f.read())
        else:
            # P2 is ASCII text
            data = []
            for word in f.read().decode().split():
                data.append(int(word))
            data = bytearray(data)
            
        return width, height, max_val, data

def main():
    pgm_path = "/home/hubert/rrg_planner/rrg_planner/maps/map_home.pgm"
    yaml_path = "/home/hubert/rrg_planner/rrg_planner/maps/map_home.yaml"
    world_path = "/home/hubert/rrg_planner/rrg_planner/maps/map_home.world"

    if not os.path.exists(pgm_path):
        print(f"Error: {pgm_path} does not exist.")
        sys.exit(1)

    print(f"Reading PGM: {pgm_path}")
    width, height, max_val, data = read_pgm(pgm_path)
    print(f"Image loaded successfully! Size: {width}x{height}, MaxVal: {max_val}")

    resolution = 0.050000
    origin_x = -10.000000
    origin_y = -10.000000
    occupied_thresh_val = int(0.65 * 255) # Threshold below which pixel is occupied


    walls = []
    
    for r in range(height):

        y = origin_y + (height - 1 - r) * resolution
        
        in_run = False
        run_start = 0
        
        for c in range(width):
            pixel_idx = r * width + c
            if pixel_idx >= len(data):
                break
            
            val = data[pixel_idx]
            # Occupied is black (val -> 0)
            is_occupied = val < 100 # Safe threshold for black pixels
            
            if is_occupied and not in_run:
                in_run = True
                run_start = c
            elif not is_occupied and in_run:
                in_run = False
                run_length = c - run_start
                col_center = run_start + (run_length - 1) / 2.0
                x = origin_x + col_center * resolution
                walls.append((x, y, run_length * resolution, resolution))
        
        if in_run:
            run_length = width - run_start
            col_center = run_start + (run_length - 1) / 2.0
            x = origin_x + col_center * resolution
            walls.append((x, y, run_length * resolution, resolution))

    print(f"Generated {len(walls)} wall segments (optimized using horizontal run-length merging).")


    with open(world_path, "w") as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write('<sdf version="1.6">\n')
        f.write('  <world name="map_home_world">\n')
        
        # Add physics and basic illumination
        f.write('    <include>\n')
        f.write('      <uri>model://ground_plane</uri>\n')
        f.write('    </include>\n')
        f.write('    <include>\n')
        f.write('      <uri>model://sun</uri>\n')
        f.write('    </include>\n')
        
        # Scene settings
        f.write('    <scene>\n')
        f.write('      <ambient>0.4 0.4 0.4 1</ambient>\n')
        f.write('      <background>0.7 0.7 0.7 1</background>\n')
        f.write('      <shadows>true</shadows>\n')
        f.write('    </scene>\n')

        # Physics performance optimization for Gazebo
        f.write('    <physics type="ode">\n')
        f.write('      <real_time_update_rate>1000.0</real_time_update_rate>\n')
        f.write('      <max_step_size>0.001</max_step_size>\n')
        f.write('      <real_time_factor>1.0</real_time_factor>\n')
        f.write('    </physics>\n')

        # Generate 3D boxes for each wall segment
        for idx, (x, y, l_x, l_y) in enumerate(walls):
            height_z = 1.0 # 1 meter height walls
            f.write(f'    <model name="wall_{idx}">\n')
            f.write('      <static>true</static>\n')
            f.write(f'      <pose>{x:.3f} {y:.3f} {height_z/2.0:.3f} 0 0 0</pose>\n')
            f.write('      <link name="link">\n')
            
            # Collision properties
            f.write('        <collision name="collision">\n')
            f.write('          <geometry>\n')
            f.write(f'            <box><size>{l_x:.3f} {l_y:.3f} {height_z:.3f}</size></box>\n')
            f.write('          </geometry>\n')
            f.write('        </collision>\n')
            
            # Visual properties
            f.write('        <visual name="visual">\n')
            f.write('          <geometry>\n')
            f.write(f'            <box><size>{l_x:.3f} {l_y:.3f} {height_z:.3f}</size></box>\n')
            f.write('          </geometry>\n')
            f.write('          <material>\n')
            f.write('            <script>\n')
            f.write('              <name>Gazebo/Grey</name>\n')
            f.write('              <uri>file://media/materials/scripts/gazebo.material</uri>\n')
            f.write('            </script>\n')
            f.write('          </material>\n')
            f.write('        </visual>\n')
            
            f.write('      </link>\n')
            f.write('    </model>\n')

        f.write('  </world>\n')
        f.write('</sdf>\n')

    print(f"Success! Gazebo world saved to: {world_path}")

if __name__ == "__main__":
    main()
