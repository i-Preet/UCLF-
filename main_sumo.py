#!/usr/bin/env python3
"""
Main entry point for UCLF simulation with SUMO integration
"""

import os
import sys

# SUMO imports (if available)
try:
    import traci
except ImportError:
    traci = None

from initialization_module import ScenarioInitializer, VehicleType
from state_management_module import VehicleStateManager
from collision_detection_module import CollisionDetector, CollisionType
from lane_change_controller import LaneChangeController
from priority_manager_module import PriorityManager
from sumo_interface import SUMOInterface

class SUMOSimulationEngine:
    """Simulation engine with SUMO integration"""
    
    def __init__(self, scenario: ScenarioInitializer, sumo_cfg: str, use_gui: bool = False):
        self.scenario = scenario
        
        # Initialize SUMO interface
        self.sumo = SUMOInterface(sumo_cfg, use_gui=use_gui)
        
        # Initialize UCLF modules
        self.state_manager = VehicleStateManager(scenario.road_config)
        self.state_manager.add_vehicles(scenario.vehicles)
        
        self.collision_detector = CollisionDetector(self.state_manager)
        self.priority_manager = PriorityManager(self.state_manager)
        self.lane_change_controller = LaneChangeController(
            self.state_manager,
            self.collision_detector
        )
        
        self.simulation_time = 0.0
        self.time_step = 0.1
        
    def initialize(self):
        """Initialize SUMO simulation"""
        print("\n" + "="*80)
        print("INITIALIZING SUMO-INTEGRATED CAV SIMULATION")
        print("="*80 + "\n")
        
        # Start SUMO
        self.sumo.start_sumo()
        
        # Load vehicle mappings
        self.sumo.load_vehicles_from_uclf(self.scenario.vehicles)
        
        # Advance SUMO a few steps to ensure vehicles are loaded
        # Vehicles with depart="0" should be added immediately, but we need to step
        if traci:
            initial_steps = 10
            for _ in range(initial_steps):
                traci.simulationStep()
            
            # Verify vehicles are in SUMO
            sumo_vehicles = traci.vehicle.getIDList()
            loaded_count = sum(1 for v in self.sumo.vehicle_mapping.values() if v in sumo_vehicles)
            print(f"✓ Loaded {loaded_count}/{len(self.sumo.vehicle_mapping)} vehicles in SUMO")
            
            if loaded_count == 0:
                print("⚠ WARNING: No CAV vehicles found in SUMO simulation!")
                if sumo_vehicles:
                    print(f"   SUMO vehicles available: {sumo_vehicles[:10]}")
                    print("   Note: Using UCLF physics engine as fallback")
                else:
                    print("   No vehicles in SUMO at all")
                print(f"   Expected vehicle IDs: {list(self.sumo.vehicle_mapping.values())}")
                print("   Simulation will continue using UCLF physics updates")
            elif loaded_count < len(self.sumo.vehicle_mapping):
                missing = [v for v in self.sumo.vehicle_mapping.values() if v not in sumo_vehicles]
                print(f"⚠ WARNING: {len(missing)} vehicles not found: {missing}")
                print("   Missing vehicles will use UCLF physics updates")
        
        print("✓ Initialization complete\n")
    
    def run_step(self):
        """Execute one simulation step"""
        # 1. Advance SUMO simulation
        self.simulation_time = self.sumo.step()
        
        # 2. Sync SUMO state to UCLF vehicles
        # Only update vehicles that exist in SUMO
        updated_count = 0
        for vehicle in self.scenario.vehicles:
            if self.sumo.update_vehicle_from_sumo(vehicle):
                updated_count += 1
        
        # If no vehicles are being updated, they may have left the network
        # In this case, use the UCLF state manager to update positions
        if updated_count == 0 and len(self.scenario.vehicles) > 0:
            # Fallback: update vehicles using UCLF physics if SUMO vehicles are gone
            # This happens when vehicles leave the network or SUMO simulation ends
            self.state_manager.step_simulation(self.time_step)
        
        # 3. Update ongoing lane changes (must happen before new decisions)
        self.lane_change_controller.update_lane_changes(self.time_step)
        
        # 4. Calculate priorities
        self.priority_manager.calculate_all_priorities(self.scenario.obstacles)
        
        # 5. Make lane change decisions (UCLF logic)
        priority_order = self.priority_manager.get_priority_order()
        
        for cav_id in priority_order:
            cav = self.state_manager.get_vehicle(cav_id)
            
            if cav is None:
                continue
            
            if cav.is_changing_lane:
                continue
            
            # Check for obstacles
            obstacle = self.lane_change_controller.detect_obstacle_ahead(
                cav, 
                self.scenario.obstacles
            )
            
            if obstacle:
                distance = obstacle.position - cav.position
                
                # Increase trigger distance for high-speed vehicles
                # At 20+ m/s, need more time to complete lane change
                trigger_distance = 50.0 if cav.velocity < 20 else 80.0
                
                if 0 < distance < trigger_distance:  # Start planning
                    target_lane = self.lane_change_controller.find_safe_target_lane(
                        cav, 
                        self.scenario.obstacles
                    )
                    
                    if target_lane:
                        # Execute lane change using UCLF controller
                        success = self.lane_change_controller.initiate_lane_change(cav_id, target_lane)
                        
                        if success:
                            # Also notify SUMO
                            self.sumo.set_lane_change(cav_id, target_lane, duration=3.0)
                            print(f"  → CAV {cav_id} changing: Lane {cav.lane} → Lane {target_lane}")
                    else:
                        # No safe lane found - slow down to buy time
                        if cav.acceleration >= 0:  # Only if not already braking
                            cav.acceleration = -2.0
                            print(f"  ⚠ CAV {cav_id} slowing down - no safe lane available (obstacle at {distance:.1f}m)")
        
        # 6. Check for vehicles ahead and apply collision avoidance
        self._apply_collision_avoidance()
        
        # 7. Check collisions
        collisions = self.collision_detector.check_all_collisions(self.scenario.obstacles)
        sumo_collisions = self.sumo.check_collisions()
        
        if sumo_collisions:
            print(f"⚠️ SUMO detected collisions: {sumo_collisions}")
        
        return {
            'time': self.simulation_time,
            'collisions': collisions,
            'sumo_collisions': sumo_collisions
        }
    
    def _apply_collision_avoidance(self):
        """Apply collision avoidance by slowing down vehicles that are too close"""
        for vehicle in self.scenario.vehicles:
            if vehicle.is_changing_lane:
                continue  # Don't interfere with lane changes
            
            # Check for obstacles ahead first - take priority over other vehicles
            obstacle_ahead = None
            obstacle_distance = float('inf')
            for obs in self.scenario.obstacles:
                if obs.lane == vehicle.lane:
                    dist = obs.position - vehicle.position
                    if 0 < dist < obstacle_distance:
                        obstacle_distance = dist
                        obstacle_ahead = obs
            
            if obstacle_ahead:
                # Approaching obstacle - slow down to allow time for lane change
                if obstacle_distance < 100:  # Within 100m of obstacle
                    if obstacle_distance < 20:
                        vehicle.acceleration = -4.0  # Hard brake if very close
                    elif obstacle_distance < 50:
                        vehicle.acceleration = -2.0  # Moderate brake
                    else:
                        vehicle.acceleration = -1.0  # Gentle brake to buy time
                # Don't accelerate when approaching obstacle
                continue
            
            # Check for vehicle ahead in same lane
            ahead_vehicle, distance = self.state_manager.get_vehicle_ahead(vehicle.id, same_lane_only=True)
            
            if ahead_vehicle:
                # Calculate safe following distance (time headway * speed)
                safe_distance = max(vehicle.velocity * 1.5 + vehicle.length, 10.0)  # At least 1.5s headway or 10m
                
                if distance < safe_distance:
                    # Too close - slow down
                    # More aggressive braking if very close
                    if distance < 5.0:
                        vehicle.acceleration = -4.5  # Hard brake
                    elif distance < safe_distance * 0.5:
                        vehicle.acceleration = -3.0  # Moderate brake
                    else:
                        vehicle.acceleration = -1.5  # Gentle brake
                elif vehicle.acceleration < 0:
                    # Far enough, can accelerate again if not at max speed
                    if vehicle.velocity < 25.0:  # Max speed check
                        vehicle.acceleration = 0.5  # Gentle acceleration
                    else:
                        vehicle.acceleration = 0.0  # Maintain speed
            else:
                # No vehicle ahead - can accelerate to desired speed
                if vehicle.velocity < 25.0:
                    vehicle.acceleration = 0.5  # Gentle acceleration
                else:
                    vehicle.acceleration = 0.0  # Maintain speed
    
    def run_simulation(self, duration: float = 20.0):
        """Run complete simulation"""
        num_steps = int(duration / self.time_step)
        
        print(f"Running simulation for {duration}s ({num_steps} steps)...\n")
        
        # Initial state
        print("INITIAL STATE:")
        self.state_manager.print_current_state()
        self.priority_manager.calculate_all_priorities(self.scenario.obstacles)
        self.priority_manager.print_priorities()
        
        collision_count = 0
        last_collision_time = -1.0  # Track when we last reported collisions
        
        for step in range(num_steps):
            result = self.run_step()
            
            # Only report collisions if they're new (not just repeated warnings)
            if result['collisions']:
                # Rate limit ALL collision reports - maximum once per second
                time_since_last_report = result['time'] - last_collision_time
                
                if time_since_last_report >= 1.0:  # Report at most once per second
                    collision_count += len(result['collisions'])
                    self.collision_detector.print_collision_report(result['collisions'])
                    last_collision_time = result['time']
                else:
                    # Still count them but don't print to reduce spam
                    collision_count += len(result['collisions'])
            
            # Print periodic updates
            if (step + 1) % 50 == 0:
                print(f"\n--- Time: {result['time']:.1f}s ---")
                self.state_manager.print_current_state()
        
        # Final summary
        print("\n" + "="*80)
        print("SIMULATION COMPLETE")
        print("="*80)
        print(f"Total Time: {self.simulation_time:.2f}s")
        print(f"Total Collision Events (UCLF): {collision_count}")
        print("="*80 + "\n")
        
        print("FINAL STATE:")
        self.state_manager.print_current_state()
    
    def cleanup(self):
        """Clean up and close SUMO"""
        self.sumo.stop_sumo()


def create_sumo_scenario():
    """Create scenario compatible with SUMO setup"""
    scenario = ScenarioInitializer()
    
    # Initialize road (should match SUMO network)
    scenario.initialize_road(num_lanes=3, road_length=500.0)
    
    # Add CAVs (IDs should match SUMO route file)
    # Note: Lanes are 1-indexed (1, 2, 3), but need to match SUMO's 0-indexed system
    scenario.add_cav(vehicle_id=1, position=50.0, lane=3, velocity=20.0)
    scenario.add_cav(vehicle_id=2, position=80.0, lane=2, velocity=18.0)
    scenario.add_cav(vehicle_id=3, position=100.0, lane=1, velocity=22.0)
    scenario.add_cav(vehicle_id=4, position=120.0, lane=2, velocity=19.0)
    scenario.add_cav(vehicle_id=5, position=150.0, lane=1, velocity=21.0)
    
    # Add obstacle (should be defined in SUMO as stopped vehicle)
    scenario.add_obstacle(obs_id=1, position=200.0, lane=3, length=15.0)
    
    return scenario


def main():
    """Main entry point"""
    print("\n" + "="*80)
    print("UCLF: CAV Lane-Changing Framework with SUMO Integration")
    print("="*80 + "\n")
    
    # Check if SUMO config file exists
    sumo_cfg_file = "sumo_files/highway.sumocfg"
    
    if not os.path.exists(sumo_cfg_file):
        print(f"ERROR: SUMO configuration file not found: {sumo_cfg_file}")
        print("\nPlease create SUMO files first:")
        print("1. Create sumo_files/ directory")
        print("2. Add highway.net.xml, highway.rou.xml, highway.sumocfg")
        print("3. See SUMO Integration Guide for details")
        return
    
    # Create scenario
    scenario = create_sumo_scenario()
    scenario.print_scenario_summary()
    
    # Choose GUI mode
    use_gui = input("Use SUMO GUI? (y/n): ").lower() == 'y'
    
    # Create engine
    engine = SUMOSimulationEngine(scenario, sumo_cfg_file, use_gui=use_gui)
    
    try:
        # Initialize
        engine.initialize()
        
        # Get simulation duration
        duration = float(input("Enter simulation duration in seconds (default 20): ") or "20")
        
        # Run simulation
        engine.run_simulation(duration=duration)
        
    except KeyboardInterrupt:
        print("\n\nSimulation interrupted by user")
    except Exception as e:
        print(f"\n\nError during simulation: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Cleanup
        engine.cleanup()


if __name__ == "__main__":
    main()