import os
import sys

# Ensure SUMO_HOME is set and tools folder is on Python path
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.path.append(r"C:\Program Files (x86)\Eclipse\Sumo\tools")

import traci
import sumolib

from typing import List, Dict, Tuple, Optional
from initialization_module import Vehicle, Obstacle, VehicleType, RoadConfig
from state_management_module import VehicleStateManager

class SUMOInterface:
    """Interface between UCLF framework and SUMO simulation"""
    
    def __init__(self, sumo_cfg_file: str, use_gui: bool = False):
        self.sumo_cfg_file = sumo_cfg_file
        self.use_gui = use_gui
        self.sumo_cmd = None
        self.is_running = False
        self.vehicle_mapping = {}  # UCLF ID -> SUMO ID
        self.reverse_mapping = {}  # SUMO ID -> UCLF ID
        
    def start_sumo(self):
        """Start SUMO simulation"""
        if 'SUMO_HOME' in os.environ:
            tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
            sys.path.append(tools)
        else:
            raise RuntimeError("Please declare environment variable 'SUMO_HOME' or install SUMO")
        
        # Check if config file exists
        if not os.path.exists(self.sumo_cfg_file):
            raise FileNotFoundError(f"SUMO config file not found: {self.sumo_cfg_file}")
        
        try:
            # Prepare SUMO command
            if self.use_gui:
                sumo_binary = sumolib.checkBinary('sumo-gui')
            else:
                sumo_binary = sumolib.checkBinary('sumo')
        except Exception as e:
            raise RuntimeError(f"Failed to find SUMO binary: {e}")
        
        self.sumo_cmd = [
            sumo_binary,
            "-c", self.sumo_cfg_file,
            "--step-length", "0.1",
            "--collision.action", "warn",
            "--no-warnings", "false"
        ]
        
        try:
            # Start TraCI
            traci.start(self.sumo_cmd)
            self.is_running = True
            print("✓ SUMO simulation started")
        except Exception as e:
            raise RuntimeError(f"Failed to start SUMO simulation: {e}")
        
    def stop_sumo(self):
        """Stop SUMO simulation"""
        if self.is_running:
            try:
                traci.close()
            except Exception as e:
                print(f"Warning: Error closing SUMO connection: {e}")
            finally:
                self.is_running = False
                print("✓ SUMO simulation stopped")
    
    def load_vehicles_from_uclf(self, vehicles: List[Vehicle]):
        """Map UCLF vehicles to SUMO vehicles"""
        for vehicle in vehicles:
            sumo_id = f"cav_{vehicle.id}"
            self.vehicle_mapping[vehicle.id] = sumo_id
            self.reverse_mapping[sumo_id] = vehicle.id
    
    def get_vehicle_state(self, vehicle_id: int) -> Dict:
        """Get current state of a vehicle from SUMO"""
        sumo_id = self.vehicle_mapping.get(vehicle_id)
        
        if not sumo_id:
            return None
        
        if not self.is_running:
            return None
        
        try:
            # Get all vehicles currently in SUMO
            sumo_vehicle_list = traci.vehicle.getIDList()
            
            # Check if vehicle exists in SUMO
            if sumo_id not in sumo_vehicle_list:
                # Vehicle not in simulation - may have left network or not yet added
                return None
            
            # Get vehicle state
            state = {
                'position': traci.vehicle.getLanePosition(sumo_id),
                'lane': traci.vehicle.getLaneIndex(sumo_id),
                'velocity': traci.vehicle.getSpeed(sumo_id),
                'acceleration': traci.vehicle.getAcceleration(sumo_id),
                'x': traci.vehicle.getPosition(sumo_id)[0],
                'y': traci.vehicle.getPosition(sumo_id)[1],
                'angle': traci.vehicle.getAngle(sumo_id)
            }
            return state
        except traci.exceptions.TraCIException as e:
            # Silent fail for vehicles that don't exist yet or have left
            return None
        except Exception as e:
            print(f"Unexpected error getting state for vehicle {vehicle_id}: {e}")
            return None
    
    def update_vehicle_from_sumo(self, vehicle: Vehicle) -> bool:
        """Update UCLF vehicle object with SUMO state"""
        state = self.get_vehicle_state(vehicle.id)
        
        if state:
            vehicle.position = state['position']
            # SUMO uses 0-indexed lanes, convert to 1-indexed
            sumo_lane = state.get('lane', 0)
            if sumo_lane >= 0:  # Valid lane index
                vehicle.lane = sumo_lane + 1
            vehicle.velocity = state['velocity']
            vehicle.acceleration = state['acceleration']
            return True
        
        return False
    
    def set_lane_change(self, vehicle_id: int, target_lane: int, duration: float = 3.0):
        """Command a vehicle to change lanes in SUMO"""
        sumo_id = self.vehicle_mapping.get(vehicle_id)
        
        if not sumo_id:
            return False
        
        # Validate target lane
        if target_lane < 1:
            return False
        
        try:
            # SUMO uses 0-indexed lanes, convert from 1-indexed
            sumo_lane_index = target_lane - 1
            if sumo_id not in traci.vehicle.getIDList():
                return False
            traci.vehicle.changeLane(sumo_id, sumo_lane_index, duration)
            print(f"  → SUMO: CAV {vehicle_id} changing to lane {target_lane}")
            return True
        except traci.exceptions.TraCIException as e:
            print(f"Error setting lane change for vehicle {vehicle_id}: {e}")
            return False
        except Exception as e:
            print(f"Unexpected error setting lane change for vehicle {vehicle_id}: {e}")
            return False
    
    def set_speed(self, vehicle_id: int, speed: float):
        """Set vehicle speed in SUMO"""
        sumo_id = self.vehicle_mapping.get(vehicle_id)
        
        if not sumo_id:
            return False
        
        try:
            traci.vehicle.setSpeed(sumo_id, speed)
            return True
        except traci.exceptions.TraCIException as e:
            print(f"Error setting speed for vehicle {vehicle_id}: {e}")
            return False
    
    def get_all_vehicles_states(self) -> Dict[int, Dict]:
        """Get states of all vehicles"""
        states = {}
        
        if not self.is_running:
            return states
        
        try:
            sumo_vehicles = traci.vehicle.getIDList()
            for uclf_id, sumo_id in self.vehicle_mapping.items():
                if sumo_id in sumo_vehicles:
                    state = self.get_vehicle_state(uclf_id)
                    if state:
                        states[uclf_id] = state
        except Exception as e:
            print(f"Error getting all vehicle states: {e}")
        
        return states
    
    def check_collisions(self) -> List[Tuple[str, str]]:
        """Check for collisions in SUMO"""
        collisions = []
        
        if not self.is_running:
            return collisions
        
        try:
            # Get collision information from SUMO
            collision_number = traci.simulation.getCollidingVehiclesNumber()
            
            if collision_number > 0:
                colliding_ids = traci.simulation.getCollidingVehiclesIDList()
                for i in range(0, len(colliding_ids), 2):
                    if i + 1 < len(colliding_ids):
                        collisions.append((colliding_ids[i], colliding_ids[i + 1]))
        except Exception as e:
            print(f"Error checking collisions: {e}")
        
        return collisions
    
    def step(self) -> float:
        """Advance SUMO simulation by one step"""
        if not self.is_running:
            return 0.0
        
        try:
            traci.simulationStep()
            return traci.simulation.getTime()
        except Exception as e:
            print(f"Error in SUMO step: {e}")
            return self.current_time if hasattr(self, 'current_time') else 0.0
    
    def get_road_config(self) -> RoadConfig:
        """Extract road configuration from SUMO network"""
        # Get edge info
        edge_id = "highway"  # Assuming highway edge
        
        try:
            edge = traci.edge.getLaneNumber(edge_id)
            length = traci.lane.getLength(f"{edge_id}_0")
            width = traci.lane.getWidth(f"{edge_id}_0")
            
            return RoadConfig(
                num_lanes=edge,
                lane_width=width,
                road_length=length
            )
        except:
            # Default fallback
            return RoadConfig(num_lanes=3, lane_width=3.5, road_length=500.0)
    
    def add_obstacle_to_sumo(self, obstacle: Obstacle):
        """Add an obstacle (stopped vehicle) to SUMO"""
        try:
            # Create a stopped vehicle at obstacle position
            sumo_lane = f"highway_{obstacle.lane - 1}"
            
            # Note: This requires the obstacle to be predefined in route file
            # or use dynamic vehicle addition
            print(f"Note: Obstacle {obstacle.id} should be defined in SUMO route file")
        except Exception as e:
            print(f"Error adding obstacle: {e}")
    
    def get_vehicle_leader(self, vehicle_id: int) -> Optional[Tuple[str, float]]:
        """Get the leader vehicle and gap"""
        sumo_id = self.vehicle_mapping.get(vehicle_id)
        
        if not sumo_id:
            return None
        
        try:
            leader_info = traci.vehicle.getLeader(sumo_id, dist=100.0)
            if leader_info:
                leader_id, gap = leader_info
                if leader_id in self.reverse_mapping:
                    uclf_leader_id = self.reverse_mapping[leader_id]
                    return (uclf_leader_id, gap)
            return None
        except:
            return None