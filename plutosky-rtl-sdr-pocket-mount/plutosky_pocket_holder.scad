// PlutoSky SDR pocket holder with side keyhole. Units: mm.
// X = width (left->right viewed from front), Y = depth (front y=0), Z = height.
$fn = 96;
DEV_L = 86; DEV_W = 65; DEV_D = 32;   // device height, width, depth
CLR = 0.4;                            // clearance per side
WALL = 2.4; FLOOR = 2.4;              // all walls, floor
RWALL = 7.0;                          // total right-side thickness at keyhole boss
BOSS_D = 28; BOSS_CH = 1.0;           // keyhole boss diameter, face-edge chamfer
FRONT_LIP = 6; FRONT_BOT = 8;         // fan window side lips, bottom lip
LEDGE_X = 5; LEDGE_Y = 4;             // floor ledge around USB-C/NIC cutout
HEAD_D = 8; SHAFT_D = 5; KH_CLR = 0.8;
SKIN_OUT = 2.0; SKIN_IN = 1.5;        // head channel depth = RWALL - SKIN_OUT - SKIN_IN
KH_FROM_TOP = 10; KH_TRAVEL = 10;
CH_V = 2.0; CH_H = 1.0;               // outer chamfers: vertical edges, top/bottom edges
LEAD = 0.8;                           // pocket rim lead-in
WIN_CH = 1.0; FLOOR_CH = 0.8; KH_CH = 0.6; // window, floor cutout, keyhole edge chamfers

IW = DEV_W + 2*CLR; ID = DEV_D + 2*CLR; IH = DEV_L;
WX = 2*WALL + IW;                     // box outer X (right wall face)
OX = WALL + IW + RWALL; OY = 2*WALL + ID; OZ = FLOOR + IH;  // OX = boss face
yc = OY/2; z_rest = OZ - KH_FROM_TOP; z_entry = z_rest - KH_TRAVEL;
cav_x0 = WALL + IW + SKIN_IN; cav_x1 = OX - SKIN_OUT;
head = HEAD_D + KH_CLR; E = 0.01;
zc = ((z_entry - head/2) + (z_rest + (SHAFT_D + 0.5)/2)) / 2; // boss centered on keyhole extent
fx0 = WALL + FRONT_LIP; fx1 = WALL + IW - FRONT_LIP; fz0 = FLOOR + FRONT_BOT;
cx0 = WALL + LEDGE_X; cx1 = WALL + IW - LEDGE_X; cy0 = WALL + LEDGE_Y; cy1 = WALL + ID - LEDGE_Y;

module bx(a, b) translate(a) cube(b - a);
module xcyl(d, x0, x1, z) translate([x0, yc, z]) rotate([0,90,0]) cylinder(h = x1-x0, d = d);
module xstad(d, x0, x1) hull() { xcyl(d, x0, x1, z_entry); xcyl(d, x0, x1, z_rest); }

module box_body() hull() {
  bx([CH_V, 0, CH_H], [WX-CH_V, OY, OZ-CH_H]);
  bx([0, CH_V, CH_H], [WX, OY-CH_V, OZ-CH_H]);
  bx([CH_H, CH_H, 0], [WX-CH_H, OY-CH_H, OZ]);
  bx([CH_V, CH_H, 0], [WX-CH_V, OY-CH_H, OZ]);
  bx([CH_H, CH_V, 0], [WX-CH_H, OY-CH_V, OZ]);
}
module bcyl(d, x0, x1, z) translate([x0, yc, z]) rotate([0,90,0]) cylinder(h = x1-x0, d = d);
module boss() {
  hull() { bcyl(BOSS_D, WX-0.5, OX-BOSS_CH, zc);                 // cylinder + face chamfer
           bcyl(BOSS_D-2*BOSS_CH, OX-BOSS_CH, OX, zc); }
  hull() { bcyl(BOSS_D, WX-0.5, WX, zc);                          // 45-deg underside, no supports
           bcyl(BOSS_D, WX-0.5, WX, zc-(OX-WX));
           bcyl(BOSS_D, WX-0.5, OX-BOSS_CH, zc); }
}
module body() union() { box_body(); boss(); }

difference() {
  body();
  bx([WALL, WALL, FLOOR], [WALL+IW, WALL+ID, OZ+1]);                       // pocket
  hull() { bx([WALL, WALL, OZ-LEAD], [WALL+IW, WALL+ID, OZ-LEAD+E]);       // rim lead-in
           bx([WALL-LEAD, WALL-LEAD, OZ], [WALL+IW+LEAD, WALL+ID+LEAD, OZ+1]); }
  bx([fx0, -1, fz0], [fx1, WALL+0.5, OZ+1]);                               // fan window
  hull() { bx([fx0, WIN_CH, fz0], [fx1, WIN_CH+E, OZ+1]);
           bx([fx0-WIN_CH, -1, fz0-WIN_CH], [fx1+WIN_CH, 0, OZ+1]); }
  bx([cx0, cy0, -1], [cx1, cy1, FLOOR+0.5]);                               // cable cutout
  hull() { bx([cx0, cy0, FLOOR_CH], [cx1, cy1, FLOOR_CH+E]);
           bx([cx0-FLOOR_CH, cy0-FLOOR_CH, -1], [cx1+FLOOR_CH, cy1+FLOOR_CH, 0]); }
  xstad(SHAFT_D + 0.5, cav_x1 - 0.2, OX + 1);                              // shaft slot
  xstad(head, cav_x0, cav_x1);                                             // head channel
  xcyl(head, cav_x1 - 0.2, OX + 1, z_entry);                               // entry hole
  hull() { xstad(SHAFT_D + 0.5, OX-KH_CH, OX-KH_CH+E);                     // slot chamfer
           xstad(SHAFT_D + 0.5 + 2*KH_CH + 2, OX, OX+1); }
  hull() { xcyl(head, OX-KH_CH, OX-KH_CH+E, z_entry);                      // entry chamfer
           xcyl(head + 2*KH_CH + 2, OX, OX+1, z_entry); }
}
