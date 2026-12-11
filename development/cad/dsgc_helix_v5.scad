/*
* Cleaned Version for DirecTV Dish Mounting
* Modified to fit under 250 mm printer height
* - 3/8" wire cutouts
* - No logos/text
* - Solid circular ring base
*/

/* [Basic settings] */
Frequency = 1700;

// CHANGED from 0.23 to 0.22 to keep height below 250 mm
Spacing = 0.22;

Turns = 6;
Polarization = "LHCP"; //[RHCP,LHCP]
Cutout_diameter = 10;
Parallel_turn = 0.25;
$fn = 100;

/* [Leg settings] */
Inner_leg_width = 6;
Outer_leg_width = 18;
Leg_wall_distance = 18;
Leg_type = "T-Beam";

/* [Base settings] */
Base_width = 10;
Base_thickness = 4;
Enable_cutout = true;

/* [Strut settings] */
Strut_thickness = 3;
Strut_angle = 55;
Bottom_strut = true;
Bottom_strut_offset = 0;
Middle_strut = true;
Top_strut = true;
Top_strut_offset = 0;

/* [Text settings] - DISABLED */
Enable_text = false;

/* [Hidden Calculations] */
Scaffold_color = [0.5,0.5,0.5];

Pol_modifier = (Polarization == "RHCP") ? 1 : -1;

Turns_rounded = floor((Turns+0.01)/(1/3))*(1/3)-(1/6);

C = 299792458;

// Wavelength in mm
Wavelength = C/Frequency/1000;

// Helix diameter
Diameter = Wavelength/PI;

// Turn spacing in mm
Spacing_distance = Wavelength*Spacing;

// Needed for pitch calculation
Circumference = PI*Diameter;

// Helix pitch angle
Pitch = atan(Spacing_distance/Circumference)*Pol_modifier;

Total_segments = Turns * 3;

Segment_height = max(Inner_leg_width, Outer_leg_width)*1.1;

Strut_offset = ((Diameter/2)/tan(Strut_angle))-Leg_wall_distance/2;

// Total scaffold height
Total_height = (Turns_rounded*Spacing_distance+Cutout_diameter*3)-Spacing_distance*Parallel_turn;

// Helpful printout in OpenSCAD console
echo("Wavelength mm =", Wavelength);
echo("Helix diameter mm =", Diameter);
echo("Turn spacing mm =", Spacing_distance);
echo("Total scaffold height mm =", Total_height);


// --- RENDER LEGS & WIRE HOLES ---
difference(){

    for (Leg = [1:1:3]){

        rotate([0,0,Leg*120-60])
        translate([Diameter/2,0,0])
        rotate([0,0,-90])

        union(){

            color(Scaffold_color)
            linear_extrude(height=Total_height){
                polygon([
                    [-Outer_leg_width/2,Leg_wall_distance/2],
                    [Outer_leg_width/2,Leg_wall_distance/2],
                    [Outer_leg_width/2,(Leg_wall_distance/2)-Inner_leg_width],
                    [Inner_leg_width/2,(Leg_wall_distance/2)-Inner_leg_width],
                    [Inner_leg_width/2,-Leg_wall_distance/2],
                    [-Inner_leg_width/2,-Leg_wall_distance/2],
                    [-Inner_leg_width/2,(Leg_wall_distance/2)-Inner_leg_width],
                    [-Outer_leg_width/2,(Leg_wall_distance/2)-Inner_leg_width]
                ]);
            }

            Top_strut_z = Total_height-Strut_thickness-Top_strut_offset;
            Bottom_strut_z = Bottom_strut_offset;
            Middle_strut_z = (Top_strut_z - Bottom_strut_z)/2+Bottom_strut_z;

            if (Bottom_strut){
                difference(){
                    translate([Inner_leg_width/2,-Leg_wall_distance/2,Bottom_strut_z])
                    rotate([0,270,0])
                    linear_extrude(height=Inner_leg_width){
                        polygon(points=[
                            [0-Strut_offset,0],
                            [Strut_thickness,0],
                            [Strut_thickness,-Diameter/2+Leg_wall_distance/2],
                            [0,-Diameter/2+Leg_wall_distance/2]
                        ]);
                    }

                    rotate([0,180,0])
                    cylinder(d=Diameter,h=Diameter);
                }
            }

            if (Top_strut){
                translate([Inner_leg_width/2,-Leg_wall_distance/2,Top_strut_z])
                rotate([0,270,0])
                linear_extrude(height=Inner_leg_width){
                    polygon(points=[
                        [0-Strut_offset,0],
                        [Strut_thickness,0],
                        [Strut_thickness,-Diameter/2+Leg_wall_distance/2],
                        [0,-Diameter/2+Leg_wall_distance/2]
                    ]);
                }
            }

            if (Middle_strut){
                translate([Inner_leg_width/2,-Leg_wall_distance/2,Middle_strut_z])
                rotate([0,270,0])
                linear_extrude(height=Inner_leg_width){
                    polygon(points=[
                        [0-Strut_offset,0],
                        [Strut_thickness,0],
                        [Strut_thickness,-Diameter/2+Leg_wall_distance/2],
                        [0,-Diameter/2+Leg_wall_distance/2]
                    ]);
                }
            }
        }
    }


    // --- CIRCULAR WIRE CUTOUTS ---
    for (Segment = [1:1:Total_segments]){

        Segment_offset = max(
            Cutout_diameter,
            ((Segment*Spacing_distance/3)-Spacing_distance*Parallel_turn)
        );

        rotate([0,0,Segment*360/3*Pol_modifier-60*Pol_modifier])
        translate([Diameter/2,0,Segment_offset])
        rotate([90+(Segment_offset == Cutout_diameter ? 0 : Pitch),0,0])
        cylinder(d=Cutout_diameter,h=Segment_height,center=true);
    }
}


// --- GENERATE BASE, CLEAN RING, NO HOLES ---
difference(){

    color(Scaffold_color)
    cylinder(
        d=Diameter+Cutout_diameter*1.5+Base_width*2,
        h=Base_thickness
    );

    union(){

        // Side cutout
        if (Enable_cutout){
            rotate([0,0,-60])
            color(Scaffold_color)
            rotate_extrude(angle=120)
            translate([Diameter/2+Base_width/2,0,0])
            square([Base_width*2+Cutout_diameter*1.5,Base_thickness*3],center=true);
        }

        // Center cutout
        translate([0,0,-1])
        color(Scaffold_color)
        cylinder(
            d=Diameter+Cutout_diameter*1.5,
            h=Base_thickness+2
        );
    }
}