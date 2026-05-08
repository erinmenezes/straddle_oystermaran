
# EMM 1/31/2025

# to create a model.sdf file of an array of baskets (oyster_basket/model.sdf)

import sdformat13 as sdf


### SIDE QUEST BUOYANCY/MASS/INERTIA CALCULATOR ###
def buoyancy(h, r):
    volume = 3.14159*r*r*h # m^3
    Fb = 1000*volume*9.8 # N
    return Fb

def longInertia(r, m):
    return 0.5*m*r*r

def shortInertia(h, r, m):
    return 0.25*m*r*r + (1/12)*m*h*h

height_b = 10 # m
radius_b = 0.01 # m
mass_b = buoyancy(height_b, radius_b)/9.8 # kg
print('mass', mass_b)
radius = 0.02 # visual
height = 0.7 # visual
mass = 50
print('longI', longInertia(radius, mass))
print('shortI', shortInertia(height, radius, mass))
###################################################




def add_basket(name, rel_name = "", new_col = False):
    if rel_name == "":
        return f"""
        <include>
            <uri>model://oyster_basket</uri>
            <name>{name}</name>
            <pose>0 0 0 0 0 0</pose>
        </include>
        """
    if new_col: # spacing was 0.7
        return f"""
        <include>
            <uri>model://oyster_basket</uri>
            <name>{name}</name>
            <pose relative_to='{rel_name}'> 0 0.8 0 0 0 0</pose> 
        </include>
        """
    return f"""
        <include>
            <uri>model://oyster_basket</uri>
            <name>{name}</name>
            <pose relative_to='{rel_name}'> 0.9 0 0 0 0 0</pose>
        </include>
        """

def add_skinny_basket(name, rel_name = "", new_col = False):
    if rel_name == "":
        return f"""
        <include>
            <uri>model://oyster_basket_skinny</uri>
            <name>{name}</name>
            <pose>0 0 0 0 0 0</pose>
        </include>
        """
    if new_col: # spacing was 0.7
        return f"""
        <include>
            <uri>model://oyster_basket_skinny</uri>
            <name>{name}</name>
            <pose relative_to='{rel_name}'> 0 0.8 0 0 0 0</pose> 
        </include>
        """
    return f"""
        <include>
            <uri>model://oyster_basket_skinny</uri>
            <name>{name}</name>
            <pose relative_to='{rel_name}'> 0.9 0 0 0 0 0</pose>
        </include>
        """

def add_joint(name_parent, name_child):
    return f"""
        <!--<joint name="{name_parent}_{name_child}_zjoint" type="revolute">
            <parent>{name_parent}::basket_body</parent>
            <child>{name_child}::basket_body</child>
            <pose>-0.45 0 0 0 0 0</pose>
            <axis>
                <xyz>0 0 1</xyz>
                <limit>
                    <lower>-1.57</lower>
                    <upper>1.57</upper>
                </limit>
                <dynamics>
                    <spring_reference> 0 </spring_reference>
                    <spring_stiffness> {SPRING_STIFFNESS} </spring_stiffness>
                    <damping> {DAMPING} </damping>
                </dynamics>
            </axis>  
        </joint>-->

        <joint name="{name_parent}_{name_child}_zjoint" type="ball">
            <parent>{name_parent}::basket_body</parent>
            <child>{name_child}::basket_body</child>
            <pose>-0.45 0 0 0 0 0</pose>
        </joint>
        """


# def add_bottom_pole():
#     length = NUM_COL*0.6 + (NUM_COL-1)*0.1
#     center_y = round(((NUM_COL - 1)/2)*0.6 + ((NUM_COL - 1)/2)*0.1, 4)
#     return f"""
#         <link name="pole_bottom">
#             <pose relative_to="basket_1_1">-0.485 {center_y} 0 1.57 0 0</pose>
#             <inertial>
#                 <mass>{NUM_COL * 2.0}</mass>
#                 <inertia>
#                 <ixx>0.01</ixx>
#                 <iyy>0.01</iyy>
#                 <izz>0.01</izz>
#                 </inertia>
#             </inertial>
#             <collision name="collision_bottom">
#                 <geometry>
#                 <cylinder>
#                     <radius> 0.02 </radius>
#                     <length> {length} </length>
#                 </cylinder>
#                 </geometry>
#             </collision>
#             <visual name="pole_visual_bottom">
#                 <geometry>
#                 <cylinder>
#                     <radius> 0.02 </radius>
#                     <length> {length} </length>
#                 </cylinder>
#                 </geometry>
#                 <material>
#                 <ambient>0.1 0.1 0.1 1</ambient>
#                 <spectral>0.1 0.1 0.1 1</spectral>
#                 <emissive>0.1 0.1 0.1 1</emissive>
#                 </material>
#             </visual>
#         </link>

#         <plugin name="vrx::PolyhedraBuoyancyDrag"
#                 filename="libPolyhedraBuoyancyDrag.so">
#             <fluid_density>1000</fluid_density>
#             <fluid_level>0.0</fluid_level>
#             <linear_drag>25.0</linear_drag>
#             <angular_drag>2.0</angular_drag>
#             <buoyancy name="collision_bottom">
#                 <link_name>pole_bottom</link_name>
#                 <pose>0 0 -0.3 0 0 0</pose>
#                 <geometry>
#                 <cylinder>
#                     <radius> 0.01 </radius>
#                     <length> {length} </length>
#                 </cylinder>
#                 </geometry>
#             </buoyancy>
#             <wavefield>
#                 <topic>/vrx/wavefield/parameters</topic>
#             </wavefield>
#         </plugin>
#         """

# def add_bottom_pole_joints():
#     pole_joint = ""
#     for i in range(NUM_COL):
#         i += 1
#         pole_joint += f"""
#         <joint name="pole_bottom_basket_1_{i}_zjoint" type="revolute">
#             <parent>pole_bottom</parent>
#             <child>basket_1_{i}::basket_body</child>
#             <pose>-0.45 0 0 0 0 0</pose>
#             <axis>
#                 <xyz>0 0 1</xyz>
#                 <limit>
#                     <lower>-1.57</lower>
#                     <upper>1.57</upper>
#                 </limit>
#                 <dynamics>
#                     <spring_reference> 0 </spring_reference>
#                     <spring_stiffness> 200 </spring_stiffness>
#                     <damping> 0 </damping>
#                 </dynamics>
#             </axis>  
#         </joint>
#         """
#     return pole_joint


# def add_top_pole():
#     length = NUM_COL*0.6 + (NUM_COL-1)*0.1
#     center_y = round(((NUM_COL - 1)/2)*0.6 + ((NUM_COL - 1)/2)*0.1, 4)
#     return f"""
#         <link name="pole_top">
#             <pose relative_to="basket_{NUM_ROW}_1">0.485 {center_y} 0 1.57 0 0</pose>
#             <inertial>
#                 <mass>{NUM_COL * 2.0}</mass>
#                 <inertia>
#                 <ixx>0.01</ixx>
#                 <iyy>0.01</iyy>
#                 <izz>0.01</izz>
#                 </inertia>
#             </inertial>
#             <collision name="collision_top">
#                 <geometry>
#                 <cylinder>
#                     <radius> 0.02 </radius>
#                     <length> {length} </length>
#                 </cylinder>
#                 </geometry>
#             </collision>
#             <visual name="pole_visual_top">
#                 <geometry>
#                 <cylinder>
#                     <radius> 0.02 </radius>
#                     <length> {length} </length>
#                 </cylinder>
#                 </geometry>
#                 <material>
#                 <ambient>0.1 0.1 0.1 1</ambient>
#                 <spectral>0.1 0.1 0.1 1</spectral>
#                 <emissive>0.1 0.1 0.1 1</emissive>
#                 </material>
#             </visual>
#         </link>

#         <plugin name="vrx::PolyhedraBuoyancyDrag"
#                 filename="libPolyhedraBuoyancyDrag.so">
#             <fluid_density>1000</fluid_density>
#             <fluid_level>0.0</fluid_level>
#             <linear_drag>25.0</linear_drag>
#             <angular_drag>2.0</angular_drag>
#             <buoyancy name="collision_top">
#                 <link_name>pole_top</link_name>
#                 <pose>0 0 -0.3 0 0 0</pose>
#                 <geometry>
#                 <cylinder>
#                     <radius> 0.01 </radius>
#                     <length> {length} </length>
#                 </cylinder>
#                 </geometry>
#             </buoyancy>
#             <wavefield>
#                 <topic>/vrx/wavefield/parameters</topic>
#             </wavefield>
#         </plugin>
#         """
 
# def add_top_pole_joints():
#     pole_joint = ""
#     for i in range(NUM_COL):
#         pole_joint += f"""
#         <joint name="pole_top_basket_{NUM_ROW}_{i+1}_zjoint" type="revolute">
#             <parent>pole_top</parent>
#             <child>basket_{NUM_ROW}_{i+1}::basket_body</child>
#             <pose>0.45 0 0 0 0 0 </pose>
#             <axis>
#                 <xyz>0 0 1</xyz>
#                 <limit>
#                     <lower>-1.57</lower>
#                     <upper>1.57</upper>
#                 </limit>
#                 <dynamics>
#                     <spring_reference> 0 </spring_reference>
#                     <spring_stiffness> 100 </spring_stiffness>
#                     <damping> 0 </damping>
#                 </dynamics>
#             </axis>  
#         </joint>
#         """
   
#     return pole_joint
#<pose>-0.45 {round(-1*(((NUM_COL - 1)/2)*0.6 + ((NUM_COL - 1)/2)*0.1) + i*0.7, 4)} 0 0 0 0</pose>


# def add_top_pole_segments():
#     segments = ""
#     for i in range(NUM_COL):
#         i += 1
        # segments += f"""
        # <link name="pole_top_{i}">
        #     <pose relative_to="basket_{NUM_ROW}_{i}">0.485 0 0 1.57 0 0</pose>
        #     <inertial>
        #         <mass> 2.0 </mass>
        #         <inertia>
        #         <ixx>0.01</ixx>
        #         <iyy>0.01</iyy>
        #         <izz>0.01</izz>
        #         </inertia>
        #     </inertial>
        #     <collision name="collision_top_{i}">
        #         <geometry>
        #         <cylinder>
        #             <radius> 0.02 </radius>
        #             <length> 0.7 </length>
        #         </cylinder>
        #         </geometry>
        #     </collision>
        #     <visual name="pole_visual_top_{i}">
        #         <geometry>
        #         <cylinder>
        #             <radius> 0.02 </radius>
        #             <length> 0.7 </length>
        #         </cylinder>
        #         </geometry>
        #         <material>
        #         <ambient>0.1 0.1 0.1 1</ambient>
        #         <spectral>0.1 0.1 0.1 1</spectral>
        #         <emissive>0.1 0.1 0.1 1</emissive>
        #         </material>
        #     </visual>
        # </link>

        # <plugin name="vrx::PolyhedraBuoyancyDrag"
        #         filename="libPolyhedraBuoyancyDrag.so">
        #     <fluid_density>1000</fluid_density>
        #     <fluid_level>0.0</fluid_level>
        #     <linear_drag>25.0</linear_drag>
        #     <angular_drag>2.0</angular_drag>
        #     <buoyancy name="collision_top_{i}">
        #         <link_name>pole_top_{i}</link_name>
        #         <pose>0 0 -0.3 0 0 0</pose>
        #         <geometry>
        #         <cylinder>
        #             <radius> 0.01 </radius>
        #             <length> 0.7 </length>
        #         </cylinder>
        #         </geometry>
        #     </buoyancy>
        #     <wavefield>
        #         <topic>/vrx/wavefield/parameters</topic>
        #     </wavefield>
        # </plugin>
        # """
    #     segments += f"""
    #     <include>
    #         <uri>model://top_pole</uri>
    #         <name>pole_top_{i}</name>
    #         <pose relative_to="basket_{NUM_ROW}_{i}">0.485 0 0 0 0 0 </pose>
    #     </include>
    #     """

    # return segments

# def add_top_pole_segment_joints():
#     pole_joint = ""
#     for i in range(NUM_COL):
#         pole_joint += f"""
#         <joint name="pole_top_{i+1}_basket_{NUM_ROW}_{i+1}_balljoint" type="revolute">
#             <parent>basket_{NUM_ROW}_{i+1}::basket_body</parent>
#             <child>pole_top_{i+1}::pole_top_link</child>
#             <pose>0 0.45 0 0 0 0 </pose>
#             <axis>
#                 <xyz>1 0 0</xyz>
#                 <limit>
#                     <lower>-1.57</lower>
#                     <upper>1.57</upper>
#                 </limit>
#                 <dynamics>
#                     <spring_reference> 0 </spring_reference>
#                     <spring_stiffness> 100 </spring_stiffness>
#                     <damping> 0 </damping>
#                 </dynamics>
#             </axis>  
#         </joint>
#         """
   
#     return pole_joint



# def add_boxes_rope(num, relative_to):
#     return f"""
#         <include>
#         <name> heavy_box_{num} </name>
#         <pose relative_to='{relative_to}'>0.425 0 -1.3 0 0 0</pose>
#         <uri>model://heavy_box</uri>
#         </include>
        
#         <include>
#         <name> pole_{num}_bottom </name>
#         <pose relative_to='{relative_to}'>0.425 0 -0.75 0 0 0</pose>
#         <uri>model://rope_pole</uri>
#         </include>

#         <include>
#         <name> pole_{num}_top </name>
#         <pose relative_to='{relative_to}'>0.425 0 -0.30 0 0 0</pose>
#         <uri>model://rope_pole</uri>
#         </include>

#         <joint name="basket_pole_{num}" type="fixed">
#             <parent>basket_{NUM_ROW}_{num}::basket_body</parent>
#             <child>pole_{num}_top::pole</child>
#             <pose>0 0 0.225 0 0 0</pose>  
#         </joint>

#         <joint name="pole_pole_{num}" type="revolute">
#             <parent>pole_{num}_top::pole</parent>
#             <child>pole_{num}_bottom::pole</child>
#             <pose>0 0 0.225 0 0 0</pose>  
#             <axis>
#                 <xyz>0 0 1</xyz>
#                 <limit>
#                     <lower>-1.57</lower>
#                     <upper>1.57</upper>
#                 </limit>
#                 <dynamics>
#                     <spring_reference> 0 </spring_reference>
#                     <spring_stiffness> 10 </spring_stiffness>
#                     <damping> 1 </damping>
#                 </dynamics>
#             </axis>
#         </joint>

#         <joint name="box_pole_{num}" type="fixed">
#             <parent>pole_{num}_bottom::pole</parent>
#             <child>heavy_box_{num}::box</child>
#             <pose>0 0 0.325 0 0 0</pose>  
#         </joint>
#         """

# def add_first_boxes_rope(num, relative_to):
#     return f"""
#         <include>
#         <name> heavy_box_{num}_first </name>
#         <pose relative_to='{relative_to}'>-0.425 0 -1.3 0 0 0</pose>
#         <uri>model://heavy_box</uri>
#         </include>
        
#         <include>
#         <name> pole_{num}_bottom_first </name>
#         <pose relative_to='{relative_to}'>-0.425 0 -0.75 0 0 0</pose>
#         <uri>model://rope_pole</uri>
#         </include>

#         <include>
#         <name> pole_{num}_top_first </name>
#         <pose relative_to='{relative_to}'>-0.425 0 -0.30 0 0 0</pose>
#         <uri>model://rope_pole</uri>
#         </include>

#         <joint name="basket_pole_{num}_first" type="fixed">
#             <parent>basket_1_{num}::basket_body</parent>
#             <child>pole_{num}_top_first::pole</child>
#             <pose>0 0 0.225 0 0 0</pose>  
#         </joint>

#         <joint name="pole_pole_{num}_first" type="revolute">
#             <parent>pole_{num}_top_first::pole</parent>
#             <child>pole_{num}_bottom_first::pole</child>
#             <pose>0 0 0.225 0 0 0</pose>  
#             <axis>
#                 <xyz>0 0 1</xyz>
#                 <limit>
#                     <lower>-1.57</lower>
#                     <upper>1.57</upper>
#                 </limit>
#                 <dynamics>
#                     <spring_reference> 0 </spring_reference>
#                     <spring_stiffness> 10 </spring_stiffness>
#                     <damping> 1 </damping>
#                 </dynamics>
#             </axis>
#         </joint>

#         <joint name="box_pole_{num}_first" type="fixed">
#             <parent>pole_{num}_bottom_first::pole</parent>
#             <child>heavy_box_{num}_first::box</child>
#             <pose>0 0 0.325 0 0 0</pose>  
#         </joint>
#         """


def add_more_joints_boxes_rope(num, relative_to):
    return f"""
        <include>
        <name> heavy_box_{num} </name>
        <pose relative_to='{relative_to}'>0.425 0 -1.3 0 0 0</pose>
        <uri>model://heavy_box</uri>
        </include>
        
        <include>
        <name> pole_{num}_bottom </name>
        <pose relative_to='{relative_to}'>0.425 0 -0.75 0 0 0</pose>
        <uri>model://rope_pole</uri>
        </include>

        <include>
        <name> pole_{num}_top </name>
        <pose relative_to='{relative_to}'>0.425 0 -0.30 0 0 0</pose>
        <uri>model://rope_pole</uri>
        </include>



        <!--<joint name="basket_pole_{num}" type="revolute">
            <parent>basket_{NUM_ROW}_{num}::basket_body</parent>
            <child>pole_{num}_top::pole</child>
            <pose>0 0 0.225 0 0 0</pose> 
            <axis>
                <xyz>1 0 0</xyz>
                <limit>
                    <lower>-1.57</lower>
                    <upper>1.57</upper>
                </limit>
                <dynamics>
                    <spring_reference> 0 </spring_reference>
                    <spring_stiffness> {SPRING_STIFFNESS} </spring_stiffness>
                    <damping> {DAMPING} </damping>
                </dynamics>
            </axis> 
        </joint>-->

        <joint name="basket_pole_{num}" type="ball">
            <parent>basket_{NUM_ROW}_{num}::basket_body</parent>
            <child>pole_{num}_top::pole</child>
            <pose>0 0 0.225 0 0 0</pose> 
        </joint>

        <joint name="pole_pole_{num}" type="fixed">
            <parent>pole_{num}_top::pole</parent>
            <child>pole_{num}_bottom::pole</child>
            <pose>0 0 0.225 0 0 0</pose>  
        </joint>

        <!--<joint name="box_pole_{num}" type="revolute">
            <parent>pole_{num}_bottom::pole</parent>
            <child>heavy_box_{num}::box</child>
            <pose>0 0 0.325 0 0 0</pose> 
            <axis>
                <xyz>1 0 0</xyz>
                <limit>
                    <lower>-1.57</lower>
                    <upper>1.57</upper>
                </limit>
                <dynamics>
                    <spring_reference> 0 </spring_reference>
                    <spring_stiffness> {SPRING_STIFFNESS} </spring_stiffness>
                    <damping> {DAMPING} </damping>
                </dynamics>
            </axis>  
        </joint> -->

        <joint name="box_pole_{num}" type="ball">
            <parent>pole_{num}_bottom::pole</parent>
            <child>heavy_box_{num}::box</child>
            <pose>0 0 0.325 0 0 0</pose> 
        </joint>
        """


def add_first_more_joints_boxes_rope(num, relative_to):
    return f"""
        <include>
        <name> heavy_box_{num}_first </name>
        <pose relative_to='{relative_to}'>-0.425 0 -1.3 0 0 0</pose>
        <uri>model://heavy_box</uri>
        </include>
        
        <include>
        <name> pole_{num}_bottom_first </name>
        <pose relative_to='{relative_to}'>-0.425 0 -0.75 0 0 0</pose>
        <uri>model://rope_pole</uri>
        </include>

        <include>
        <name> pole_{num}_top_first </name>
        <pose relative_to='{relative_to}'>-0.425 0 -0.30 0 0 0</pose>
        <uri>model://rope_pole</uri>
        </include>

        <!--<joint name="basket_pole_{num}_first" type="revolute">
            <parent>basket_1_{num}::basket_body</parent>
            <child>pole_{num}_top_first::pole</child>
            <pose>0 0 0.225 0 0 0</pose>  
            <axis>
                <xyz>0 0 1</xyz>
                <limit>
                    <lower>-1.57</lower>
                    <upper>1.57</upper>
                </limit>
                <dynamics>
                    <spring_reference> 0 </spring_reference>
                    <spring_stiffness> {SPRING_STIFFNESS} </spring_stiffness>
                    <damping> {DAMPING} </damping>
                </dynamics>
            </axis>
        </joint>-->

        <joint name="basket_pole_{num}_first" type="ball">
            <parent>basket_1_{num}::basket_body</parent>
            <child>pole_{num}_top_first::pole</child>
            <pose>0 0 0.225 0 0 0</pose>  
        </joint>



        <joint name="pole_pole_{num}_first" type="fixed">
            <parent>pole_{num}_top_first::pole</parent>
            <child>pole_{num}_bottom_first::pole</child>
            <pose>0 0 0.225 0 0 0</pose>  
        </joint>

        <!--<joint name="box_pole_{num}_first" type="revolute">
            <parent>pole_{num}_bottom_first::pole</parent>
            <child>heavy_box_{num}_first::box</child>
            <pose>0 0 0.325 0 0 0</pose>  
            <axis>
                <xyz>1 0 0</xyz>
                <limit>
                    <lower>-1.57</lower>
                    <upper>1.57</upper>
                </limit>
                <dynamics>
                    <spring_reference> 0 </spring_reference>
                    <spring_stiffness> {SPRING_STIFFNESS} </spring_stiffness>
                    <damping> {DAMPING} </damping>
                </dynamics>
            </axis>
        </joint> -->

        <joint name="box_pole_{num}_first" type="ball">
            <parent>pole_{num}_bottom_first::pole</parent>
            <child>heavy_box_{num}_first::box</child>
            <pose>0 0 0.325 0 0 0</pose>  
        </joint>
        """



def addPosePublisher():
    return f"""
        <plugin filename="libgz-sim-pose-publisher-system.so" name="gz::sim::systems::PosePublisher">
            <publish_link_pose>false</publish_link_pose>
            <publish_sensor_pose>false</publish_sensor_pose>
            <publish_collision_pose>false</publish_collision_pose>
            <publish_visual_pose>false</publish_visual_pose>
            <publish_nested_model_pose>true</publish_nested_model_pose>
            <publish_model_pose>true</publish_model_pose>
            <use_pose_vector_msg>false</use_pose_vector_msg>
            <static_publisher>false</static_publisher>
            <static_update_frequency>1</static_update_frequency>
        </plugin> """


header = """
<!-- built from src/createBasketArray.py -->

<sdf version="1.7">
  <model name="basket_array">
    <static>false</static>
    <self_collide>true</self_collide>
"""

footer = """
  </model>
</sdf>
"""


NUM_COL = 3
NUM_ROW = 6

SPRING_STIFFNESS = 0.0
DAMPING = 0.0


sdf_string = header 

# adding baskets; # basket labeling: basket_ROW_COL
for c in range(NUM_COL):
    c += 1

    # adding first basket in column
    col_starter = "basket_1_" + str(c)
    if c > 1:
        sdf_string += add_skinny_basket(col_starter, prev_col_starter, True)
    else: # very first basket (basket_1_1)
        sdf_string += add_skinny_basket(col_starter)
    prev_col_starter = col_starter
    prev_basket = col_starter

    # adding heavy box for first basket in column
    sdf_string += add_first_more_joints_boxes_rope(c, col_starter)

    # adding remaining baskets in column
    for r in range(NUM_ROW - 1):
        r += 2
        basket = "basket_" + str(r) + "_" + str(c)

        sdf_string += add_joint(prev_basket, basket)
        sdf_string += add_skinny_basket(basket, prev_basket)
        prev_basket = basket

    # add heavy box
    sdf_string += add_more_joints_boxes_rope(c, basket)

    
# adding poles
# sdf_string += add_bottom_pole() + add_bottom_pole_joints() #+ add_top_pole_segments() + add_top_pole_segment_joints()

sdf_string += addPosePublisher()

sdf_string += footer

# print(sdf_string)

with open("/home/emenezes/oyster_sim/vrx_ws/src/vrx/vrx_gz/models/basket_array/model.sdf", "w") as f:
    f.write(sdf_string)