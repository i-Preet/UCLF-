import numpy as np
from typing import List, Tuple, Optional
from initialization_module import Vehicle, Obstacle, VehicleType, LaneAction
from state_management_module import VehicleStateManager
from collision_detection_module import CollisionDetector

class LaneChangeController:
    """Handles lane change decisions and execution for CAVs"""
    
    def __init__(self, state_manager: VehicleStateManager, collision_detector: CollisionDetector):
        self.state_manager = state_manager
        self.collision_detector = collision_detector
        self.lane_change_duration = 3.0  # seconds to complete lane change
        self.obstacle_detection_range = 100.0  # meters
        self.safe_distance = 15.0  # minimum safe distance for lane change
        
    def detect_obstacle_ahead(self, vehicle: Vehicle, obstacles: List[Obstacle]) -> Optional[Obstacle]:
        """Detect if there's an obstacle ahead in the vehicle's lane"""
        closest_obstacle = None
        min_distance = float('inf')
        
        for obs in obstacles:
            if obs.lane == vehicle.lane:
                distance = obs.position - vehicle.position
                if 0 < distance < self.obstacle_detection_range:
                    if distance < min_distance:
                        min_distance = distance
                        closest_obstacle = obs
        
        return closest_obstacle
    
    def find_safe_target_lane(self, vehicle: Vehicle, obstacles: List[Obstacle]) -> Optional[int]:
        """Find the safest lane for the vehicle to change to"""
        current_lane = vehicle.lane
        road_config = self.state_manager.road_config
        
        # Validate current lane
        if current_lane < 1 or current_lane > road_config.num_lanes:
            return None
        
        # Get all possible target lanes (left and right)
        possible_lanes = []
        if current_lane > 1:
            possible_lanes.append(current_lane - 1)  # Left lane
        if current_lane < road_config.num_lanes:
            possible_lanes.append(current_lane + 1)  # Right lane
        
        # Score each possible lane
        lane_scores = {}
        for target_lane in possible_lanes:
            score = self._evaluate_lane_safety(vehicle, target_lane, obstacles)
            if score is not None:
                lane_scores[target_lane] = score
        
        # Return the safest lane (highest score)
        if lane_scores:
            return max(lane_scores, key=lane_scores.get)
        
        return None
    
    def _evaluate_lane_safety(self, vehicle: Vehicle, target_lane: int, 
                               obstacles: List[Obstacle]) -> Optional[float]:
        """Evaluate safety score for a target lane (higher is better)"""
        score = 100.0
        
        # Check for obstacles in target lane
        for obs in obstacles:
            if obs.lane == target_lane:
                distance = obs.position - vehicle.position
                if -20 < distance < 150:  # Check ahead and slightly behind
                    if distance < 50:
                        return None  # Too close to obstacle
                    score -= (100 - distance) / 2  # Penalty for distant obstacles
        
        # Check for other vehicles in target lane
        target_lane_vehicles = self.state_manager.get_vehicles_in_lane(target_lane)
        
        for other in target_lane_vehicles:
            if other.id == vehicle.id:
                continue
            
            distance = abs(other.position - vehicle.position)
            
            # Too close - unsafe
            if distance < self.safe_distance:
                return None
            
            # Penalty for nearby vehicles
            if distance < 30:
                score -= (30 - distance) * 2
        
        # Bonus for empty lanes
        if len(target_lane_vehicles) == 0:
            score += 20
        
        return score
    
    def initiate_lane_change(self, vehicle_id: int, target_lane: int) -> bool:
        """Initiate a lane change for a CAV"""
        vehicle = self.state_manager.get_vehicle(vehicle_id)
        if vehicle is None:
            return False
        
        if vehicle.is_changing_lane:
            return False  # Already changing lanes
        
        # Validate target lane
        if target_lane < 1 or target_lane > self.state_manager.road_config.num_lanes:
            return False
        
        # Final safety check
        if not self.collision_detector.is_lane_change_safe(vehicle_id, target_lane):
            return False
        
        vehicle.target_lane = target_lane
        vehicle.is_changing_lane = True
        vehicle.lane_change_progress = 0.0
        
        print(f"  → CAV {vehicle_id} initiating lane change: Lane {vehicle.lane} → Lane {target_lane}")
        return True
    
    def update_lane_changes(self, dt: float):
        """Update progress of ongoing lane changes"""
        for vehicle in self.state_manager.get_all_vehicles():
            if vehicle.is_changing_lane:
                # Update progress
                vehicle.lane_change_progress += dt / self.lane_change_duration
                
                # Complete lane change
                if vehicle.lane_change_progress >= 1.0:
                    vehicle.lane = vehicle.target_lane
                    vehicle.is_changing_lane = False
                    vehicle.lane_change_progress = 0.0
                    vehicle.target_lane = None
                    print(f"  ✓ CAV {vehicle.id} completed lane change to Lane {vehicle.lane}")
    
    def process_all_cavs(self, obstacles: List[Obstacle]):
        """Process all CAVs for potential lane changes"""
        cavs = self.state_manager.get_vehicles_by_type(VehicleType.CAV)
        
        for cav in cavs:
            # Skip if already changing lanes
            if cav.is_changing_lane:
                continue
            
            # Check for obstacles ahead
            obstacle = self.detect_obstacle_ahead(cav, obstacles)
            
            if obstacle:
                distance_to_obstacle = obstacle.position - cav.position
                
                # Need to change lanes
                if distance_to_obstacle < 50:  # Start planning when within 50m
                    target_lane = self.find_safe_target_lane(cav, obstacles)
                    
                    if target_lane:
                        self.initiate_lane_change(cav.id, target_lane)
                    else:
                        # No safe lane - slow down
                        cav.acceleration = -2.0
                        print(f"  ⚠ CAV {cav.id} slowing down - no safe lane available")