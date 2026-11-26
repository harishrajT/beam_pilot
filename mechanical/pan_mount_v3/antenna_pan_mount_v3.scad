// Antenna Aligner - pan mechanism v3 (EE356 G14)
// Metal base + 3/4" PVC female socket on the lid, printed holder plugs into the socket.
// Open in OpenSCAD (free), pick PART below, press F6, then File > Export > STL.
// z = 0 is the top surface of the enclosure lid (= bottom of the metal base).

PART = "assembly"; // "holder" | "bracket" | "hub" | "spacer" | "sleeve" | "template" | "fit_test" | "assembly"

/* ---------- parameters (mm) ---------- */
// metal base + PVC fitting (MEASURE BASE_H and DISC_T)
BASE_H     = 50;     // disc bottom -> top rim of PVC socket
DISC_T     = 12;     // metal disc thickness
SOCK_DEPTH = 16;     // PVC socket depth
PLUG_D     = 24.9;   // plug OD for the 25 mm socket
PLUG_H     = SOCK_DEPTH - 0.5;

// bearing holder
TUBE_D    = 32;      // same as PVC socket OD
TUBE_H    = 80;      // tube above the socket
BRG_D     = 22.15;   // bottom 608 pocket (press fit) - tune with the fit test
BRG_TOP_D = BRG_D + 0.1;  // top pocket, sliding fit
BRG_H     = 7;
MID_D     = 22.6;    // bore between bearings (bottom bearing slides through)
LAND_R    = 9.5;     // flat seat under the bottom bearing
PLUG_BORE = 14;      // rod clearance through the plug
NUT_AF    = 13.3;    // M8 nut trap in the hub (nut is 13 AF)
SLEEVE_OD = 11.5; SLEEVE_ID = 8.4;

// lid, bolts, motor bracket
LID_T     = 3;
ROD_X = 68; ROD_Y = 38;   // 4 x M4 bolts through metal base + lid + bracket ring
BOLT_D    = 4.5;
FL_D      = 88;      // bracket ring / template diameter
LID_HOLE  = 26;
BR_H      = 50;      // lid underside -> motor face
RING_T    = 5;
BR_R1     = 26;  BR_R2 = 30;
PLATE_T   = 5;
NEMA_PILOT = 22.5; NEMA_HOLE = 3.4; NEMA_SP = 31;

// antenna hub
HUB_D     = 40;
HUB_POCKET_H = 7; HUB_FLOOR = 5;
PIPE_OD   = 25;      // mast pipe the Yagi clamps to
SOCK_WALL = 4;  SOCK_H = 25;
ROD_D     = 8.6;

// derived positions
Z_PLUG = BASE_H - PLUG_H;
Z_TOP  = BASE_H + TUBE_H;
GAP    = TUBE_H - 2*BRG_H;          // sleeve length
HUB_Z0 = Z_TOP + 10;
ROD_BOT = -LID_T - BR_H + 26;
ROD_TOP = HUB_Z0 + HUB_POCKET_H + HUB_FLOOR + 8;
echo(str("M8 rod length = ", ROD_TOP - ROD_BOT, " mm, sleeve = ", GAP, " mm"));

$fn = 120;
e = 0.01;

module bolt_holes(d = BOLT_D, h = 400)
  for (sx = [-1, 1], sy = [-1, 1]) translate([sx*ROD_X/2, sy*ROD_Y/2, -h/2]) cylinder(d = d, h = h);

// local z: 0 = plug bottom. Print upside down (top end on the bed).
module holder() difference() {
  union() {
    cylinder(d = PLUG_D, h = PLUG_H + e);
    translate([0, 0, PLUG_H]) cylinder(d = TUBE_D, h = TUBE_H);
  }
  translate([0, 0, -e]) cylinder(d = PLUG_BORE, h = PLUG_H - 2.5 + 2*e);                         // rod clearance
  translate([0, 0, PLUG_H - 2.5]) cylinder(r1 = PLUG_BORE/2, r2 = LAND_R, h = 2.5 + e);          // 45 deg cone
  translate([0, 0, PLUG_H]) cylinder(d = BRG_D, h = BRG_H + e);                                 // bottom bearing
  translate([0, 0, PLUG_H + BRG_H]) cylinder(d = MID_D, h = TUBE_H - 2*BRG_H + e);
  translate([0, 0, PLUG_H + TUBE_H - BRG_H]) cylinder(d = BRG_TOP_D, h = BRG_H + 1);           // top bearing
}

module sleeve() difference() { cylinder(d = SLEEVE_OD, h = GAP); translate([0, 0, -1]) cylinder(d = SLEEVE_ID, h = GAP + 2); }

module bracket() {
  z_top = -LID_T; z_ring = z_top - RING_T; z_m = -LID_T - BR_H; z_pl = z_m + PLATE_T;
  s = NEMA_SP/2;
  difference() {
    union() {
      translate([0, 0, z_m]) cylinder(r = BR_R2, h = PLATE_T);                     // motor plate
      translate([0, 0, z_ring]) cylinder(d = FL_D, h = RING_T);                    // ring under lid
      translate([0, 0, z_pl - e]) difference() {                                   // wall
        cylinder(r = BR_R2, h = z_ring - z_pl + 2*e);
        translate([0, 0, -1]) cylinder(r = BR_R1, h = 200);
        for (m = [0, 1]) mirror([m, 0, 0])                                         // coupler windows
          translate([0, 0, 3]) linear_extrude(z_ring - z_pl - 6)
            polygon([[0, 0], [60*cos(50), -60*sin(50)], [60, -60*sin(50)], [60, 60*sin(50)], [60*cos(50), 60*sin(50)]]);
      }
    }
    translate([0, 0, z_m - 1]) cylinder(d = NEMA_PILOT, h = PLATE_T + 2);
    for (x = [-s, s], y = [-s, s]) translate([x, y, z_m - 1]) cylinder(d = NEMA_HOLE, h = PLATE_T + 2);
    translate([0, 0, z_ring - 1]) cylinder(r = BR_R1 - 1, h = RING_T + 2);
    bolt_holes();
  }
}

// local z: 0 = hub bottom
module hub() {
  z2 = HUB_POCKET_H + HUB_FLOOR; sid = PIPE_OD + 0.6;
  difference() {
    union() {
      cylinder(d = HUB_D, h = z2);
      translate([HUB_D/2 - 3, -3, 0]) cube([10, 6, z2]);                           // home / end-stop flag
      translate([0, 0, z2 - e]) cylinder(d = sid + 2*SOCK_WALL, h = SOCK_H + e);
    }
    translate([0, 0, -e]) rotate(30) cylinder(d = NUT_AF/cos(30), h = HUB_POCKET_H + e, $fn = 6);
    translate([0, 0, -1]) cylinder(d = ROD_D, h = 50);
    translate([0, 0, z2]) cylinder(d = sid, h = SOCK_H + 1);
  }
}

module spacer() difference() { cylinder(d = 11.5, h = 2); translate([0, 0, -1]) cylinder(d = 8.4, h = 4); }

// drill template for the lid AND the metal base; centre hole slides onto the M8 rod
module template() difference() {
  cylinder(d = FL_D, h = 2);
  translate([0, 0, -1]) cylinder(d = 8.5, h = 4);
  bolt_holes();
  translate([0, 0, 1.4]) difference() { cylinder(d = LID_HOLE + 0.8, h = 1); translate([0, 0, -1]) cylinder(d = LID_HOLE - 0.8, h = 3); }
}

// small test print: plug fit in the PVC socket + bottom bearing pocket
module fit_test() difference() {
  union() { cylinder(d = PLUG_D, h = 6 + e); translate([0, 0, 6]) cylinder(d = TUBE_D, h = 7); }
  translate([0, 0, -1]) cylinder(r = LAND_R, h = 20);
  translate([0, 0, 6]) cylinder(d = BRG_D, h = 8);
}

if (PART == "holder")   translate([0, 0, PLUG_H + TUBE_H]) rotate([180, 0, 0]) holder();
if (PART == "bracket")  rotate([180, 0, 0]) translate([0, 0, LID_T]) bracket();
if (PART == "hub")      hub();
if (PART == "spacer")   spacer();
if (PART == "sleeve")   sleeve();
if (PART == "template") template();
if (PART == "fit_test") fit_test();
if (PART == "assembly") {
  color("SteelBlue") translate([0, 0, Z_PLUG]) holder();
  color("HotPink") translate([0, 0, BASE_H + BRG_H]) sleeve();
  color("DarkOrange") bracket();
  color("SeaGreen") translate([0, 0, HUB_Z0]) hub();
  color("SlateGray") difference() {                                                  // metal base (approx.)
    union() { cylinder(d = 120, h = DISC_T); cylinder(d = 40, h = DISC_T + 10); }
    translate([0, 0, -1]) cylinder(d = 12, h = 100); bolt_holes();
  }
  color("LightSlateGray") translate([0, 0, BASE_H - SOCK_DEPTH]) difference() {    // PVC socket
    cylinder(d = 32, h = SOCK_DEPTH); translate([0, 0, -1]) cylinder(d = 25, h = SOCK_DEPTH + 2);
  }
  color("Silver", 0.4) translate([-75, -75, -LID_T]) difference() {
    cube([150, 150, LID_T]); translate([75, 75, -1]) cylinder(d = LID_HOLE, h = 10); translate([75, 75, 0]) bolt_holes();
  }
  color("DimGray") translate([-21.15, -21.15, -LID_T - BR_H - 40]) cube([42.3, 42.3, 40]);
  color("Gray") translate([0, 0, ROD_BOT]) cylinder(d = 8, h = ROD_TOP - ROD_BOT);
}
