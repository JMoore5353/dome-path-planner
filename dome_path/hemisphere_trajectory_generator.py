import numpy as np
import pandas as pd

class HemisphereTrajectoryGenerator:
    def __init__(self, radius, num_geodesics, v_max, a_max, freq=100):
        self.R = radius
        self.num_arcs = num_geodesics
        self.v_max = v_max
        self.a_max = a_max
        self.dt = 1.0 / freq
        
        # Validate centripetal acceleration: a = v^2 / R
        required_a = (v_max**2) / radius
        if required_a > a_max:
            raise ValueError(f"Centripetal acceleration {required_a:.2f} exceeds a_max {a_max}")

        # Calculate starting latitude based on 2m height constraint
        # sin(phi) = z / R -> in NED, z is -2 for 2m altitude
        self.phi_start = np.arcsin(2.0 / radius) 

    def generate_trajectory(self):
        trajectory = []
        # Longitudinal spacing
        longitudes = np.linspace(0, np.pi, self.num_arcs, endpoint=False)

        curr_lon = longitudes[0]
        dlon = longitudes[1] - longitudes[0]
        for i, lon in enumerate(longitudes):
            # 1. Geodesic Arc
            arc_points = self._generate_arc(curr_lon)
            trajectory.extend(arc_points)

            # 2. Straight Line Reset (to next arc start)
            if i < self.num_arcs - 1:
                next_lon = np.mod(curr_lon + dlon + np.pi, 2*np.pi)
                reset_points = self._generate_reset(arc_points[-1], next_lon)
                trajectory.extend(reset_points)

            curr_lon = next_lon
        return trajectory

    def _generate_arc(self, lon):
        points = []
        # Length of arc from -phi_start to +phi_start through the pole (pi/2)
        # Total angular distance: (pi/2 - phi_start) * 2
        total_angle = (np.pi/2 - self.phi_start) * 2
        duration = (self.R * total_angle) / self.v_max
        steps = int(duration / self.dt)
        
        # Heading: Perpendicular to the longitude line
        # TODO: Heading is not mapped correctly. It is between 0 and 2pi, so the heading rates get mapped weird.
        heading = lon + np.pi/2 
        
        for step in range(steps):
            t = step * self.dt
            # Angle along the geodesic
            alpha = self.phi_start + (total_angle * (t / duration))
            
            # Spherical to NED: North = R*cos(lat)*cos(lon), East = R*cos(lat)*sin(lon), Down = -R*sin(lat)
            # For a geodesic over the pole, we vary latitude from phi_start to pi - phi_start
            pos = np.array([
                self.R * np.cos(alpha) * np.cos(lon),
                self.R * np.cos(alpha) * np.sin(lon),
                -self.R * np.sin(alpha)
            ])
            
            # Velocity: Tangent to the arc
            vel = np.array([
                -self.v_max * np.sin(alpha) * np.cos(lon),
                -self.v_max * np.sin(alpha) * np.sin(lon),
                -self.v_max * np.cos(alpha)
            ])
            
            # Accel: Centripetal (points to origin)
            acc = (-self.v_max**2 / self.R) * (pos / self.R)
            
            points.append({'pos': pos, 'vel': vel, 'acc': acc, 'psi': heading, 'psi_dot': 0.0})
        return points

    def _generate_reset(self, last_point, next_lon):
        # Start of next arc
        start_pos_next = np.array([
            self.R * np.cos(self.phi_start) * np.cos(next_lon),
            self.R * np.cos(self.phi_start) * np.sin(next_lon),
            -self.R * np.sin(self.phi_start)
        ])
        
        dist = np.linalg.norm(start_pos_next - last_point['pos'])
        duration = dist / self.v_max
        steps = int(duration / self.dt)
        
        target_heading = next_lon + np.pi/2
        heading_rate = (target_heading - last_point['psi']) / duration
        
        points = []
        for step in range(steps):
            frac = step / steps
            pos = last_point['pos'] + frac * (start_pos_next - last_point['pos'])
            vel = (start_pos_next - last_point['pos']) / duration
            acc = np.zeros(3)
            psi = last_point['psi'] + heading_rate * (step * self.dt)
            
            points.append({'pos': pos, 'vel': vel, 'acc': acc, 'psi': psi, 'psi_dot': heading_rate})
        return points

    def save_to_csv(self, trajectory, filename="trajectory.csv"):
        data = []
        for p in trajectory:
            data.append([
                *p['pos'], *p['vel'], *p['acc'], p['psi'], p['psi_dot']
            ])
        df = pd.DataFrame(data, columns=['px', 'py', 'pz', 'vx', 'vy', 'vz', 'ax', 'ay', 'az', 'yaw', 'yaw_rate'])
        df.to_csv(filename, index=False)

# Example Usage
# gen = HemisphereTrajectoryGenerator(radius=10.0, num_geodesics=8, v_max=2.0, a_max=5.0)
# traj = gen.generate_trajectory()
# gen.save_to_csv(traj)
