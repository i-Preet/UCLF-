#!/usr/bin/env python3
"""
Script to automatically generate SUMO configuration files
"""

import os

def create_directory():
    """Create sumo_files directory"""
    if not os.path.exists('sumo_files'):
        os.makedirs('sumo_files')
        print("✓ Created sumo_files/ directory")
    else:
        print("✓ sumo_files/ directory already exists")

def generate_network_file():
    """Generate highway.net.xml"""
    content = """<?xml version="1.0" encoding="UTF-8"?>
<net version="1.9" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
    <location netOffset="0.00,0.00" convBoundary="0.00,0.00,500.00,0.00" origBoundary="0.00,0.00,500.00,0.00" projParameter="!"/>
    
    <edge id="highway" from="start" to="end" priority="13" numLanes="3" speed="33.33">
        <lane id="highway_0" index="0" speed="33.33" length="500.00" shape="0.00,-8.00 500.00,-8.00"/>
        <lane id="highway_1" index="1" speed="33.33" length="500.00" shape="0.00,-4.80 500.00,-4.80"/>
        <lane id="highway_2" index="2" speed="33.33" length="500.00" shape="0.00,-1.60 500.00,-1.60"/>
    </edge>
    
    <junction id="start" type="dead_end" x="0.00" y="0.00" incLanes="" intLanes="" shape="0.00,-0.00 0.00,-9.60"/>
    <junction id="end" type="dead_end" x="500.00" y="0.00" incLanes="highway_0 highway_1 highway_2" intLanes="" shape="500.00,-9.60 500.00,-0.00"/>
</net>
"""
    
    with open('sumo_files/highway.net.xml', 'w') as f:
        f.write(content)
    print("✓ Generated highway.net.xml")

def generate_route_file():
    """Generate highway.rou.xml"""
    content = """<?xml version="1.0" encoding="UTF-8"?>
<routes xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
    <!-- CAV Vehicle Type with CACC model -->
    <vType id="cav" accel="2.6" decel="4.5" sigma="0.0" length="4.5" width="2.0"
           minGap="2.5" maxSpeed="35" speedFactor="1.0" speedDev="0"
           carFollowModel="CACC" tau="1.0"
           lcStrategic="100" lcCooperative="1.0" lcSpeedGain="1.0"/>
    
    <!-- Route definition -->
    <route id="route0" edges="highway"/>
    
    <!-- CAV Vehicles matching UCLF scenario -->
    <vehicle id="cav_1" type="cav" route="route0" depart="0" 
             departLane="2" departPos="50" departSpeed="20" color="0,0,255"/>
    
    <vehicle id="cav_2" type="cav" route="route0" depart="0" 
             departLane="1" departPos="80" departSpeed="18" color="0,0,255"/>
    
    <vehicle id="cav_3" type="cav" route="route0" depart="0" 
             departLane="0" departPos="100" departSpeed="22" color="0,0,255"/>
    
    <vehicle id="cav_4" type="cav" route="route0" depart="0" 
             departLane="1" departPos="120" departSpeed="19" color="0,0,255"/>
    
    <vehicle id="cav_5" type="cav" route="route0" depart="0" 
             departLane="0" departPos="150" departSpeed="21" color="0,0,255"/>
</routes>
"""
    
    with open('sumo_files/highway.rou.xml', 'w') as f:
        f.write(content)
    print("✓ Generated highway.rou.xml")

def generate_additional_file():
    """Generate obstacles.add.xml"""
    content = """<?xml version="1.0" encoding="UTF-8"?>
<additional xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
    <!-- Obstacle as stopped vehicle in lane 3 -->
    <vehicle id="obstacle_1" type="cav" route="route0" depart="0" 
             departLane="2" departPos="200" departSpeed="0" color="255,0,0">
        <stop lane="highway_2" endPos="215" duration="10000"/>
    </vehicle>
    
    <!-- Optional: Add lane closures or other traffic elements here -->
</additional>
"""
    
    with open('sumo_files/obstacles.add.xml', 'w') as f:
        f.write(content)
    print("✓ Generated obstacles.add.xml")

def generate_config_file():
    """Generate highway.sumocfg"""
    content = """<?xml version="1.0" encoding="UTF-8"?>
<configuration xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
    <input>
        <net-file value="highway.net.xml"/>
        <route-files value="highway.rou.xml"/>
        <additional-files value="obstacles.add.xml"/>
    </input>
    
    <time>
        <begin value="0"/>
        <end value="100"/>
        <step-length value="0.1"/>
    </time>
    
    <processing>
        <collision.check-junctions value="true"/>
        <collision.action value="warn"/>
        <lateral-resolution value="0.8"/>
    </processing>
    
    <report>
        <verbose value="false"/>
        <no-step-log value="true"/>
    </report>
    
    <gui_only>
        <start value="true"/>
        <quit-on-end value="false"/>
    </gui_only>
</configuration>
"""
    
    with open('sumo_files/highway.sumocfg', 'w') as f:
        f.write(content)
    print("✓ Generated highway.sumocfg")

def generate_view_settings():
    """Generate GUI view settings"""
    content = """<viewsettings>
    <scheme name="real world"/>
    <delay value="100"/>
    <viewport zoom="500" x="250" y="0"/>
</viewsettings>
"""
    
    with open('sumo_files/view.xml', 'w') as f:
        f.write(content)
    print("✓ Generated view.xml (GUI settings)")

def main():
    """Generate all SUMO files"""
    print("\n" + "="*60)
    print("SUMO Files Generator for CAV Simulation")
    print("="*60 + "\n")
    
    create_directory()
    generate_network_file()
    generate_route_file()
    generate_additional_file()
    generate_config_file()
    generate_view_settings()
    
    print("\n" + "="*60)
    print("All SUMO files generated successfully!")
    print("="*60)
    print("\nGenerated files in sumo_files/:")
    print("  - highway.net.xml      (Road network)")
    print("  - highway.rou.xml      (Vehicle routes)")
    print("  - obstacles.add.xml    (Obstacles)")
    print("  - highway.sumocfg      (Configuration)")
    print("  - view.xml             (GUI settings)")
    
    print("\nNext steps:")
    print("1. Test SUMO setup:")
    print("   sumo-gui -c sumo_files/highway.sumocfg")
    print("\n2. Run Python simulation:")
    print("   python main_sumo.py")
    print("="*60 + "\n")

if __name__ == "__main__":
    main()