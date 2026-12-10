// Plataforma para el cubo de 30 mm - carrito MicroROS-Pi5 (G4, CapyTown)
// Va en la parte trasera del techo, del lado de las rejillas (lejos de los cables).
// Todas las medidas en mm. Cambia los parametros y vuelve a exportar (F6 -> STL).

cubo      = 30;    // lado del cubo
holgura   = 0.75;  // espacio libre por lado alrededor del cubo
alto_guia = 10;    // altura de las guias (cubo 30 -> el gripper agarra los 20 mm de arriba)
chaflan   = 3;     // cuanto se abre la guia arriba (embudo: centra el cubo si cae corrido)
pared     = 4.75;  // grosor de la guia en la base
brazo_L   = 9;     // largo de cada brazo de la "L" de las esquinas (lados abiertos para el gripper)
base_z    = 2.5;   // grosor de la base
margen    = 1.5;   // borde de la base alrededor de las guias
extra_frente = 4;  // base mas larga adelante para la flecha FRENTE
radio     = 3;     // esquinas redondeadas de la base

h  = cubo/2 + holgura;     // medio hueco (15.75)
ho = h + pared;            // medio exterior de las guias (20.5)
hb = ho + margen;          // medio de la base (22)

module base() {
    hull() for (x = [-hb + radio, hb - radio], y = [-hb + radio, hb + extra_frente - radio])
        translate([x, y, 0]) cylinder(r = radio, h = base_z, $fn = 40);
}

// Una guia de esquina en L (esquina +x +y), con la cara interior inclinada.
module polyhedron_L() {
    // brazo a lo largo de X (pared del lado +Y)
    hull() {
        translate([h + pared - brazo_L - pared, h, base_z]) cube([brazo_L + pared, pared, 0.01]);
        translate([h + pared - brazo_L - pared, h + chaflan, base_z + alto_guia - 0.01]) cube([brazo_L + pared, pared - chaflan, 0.01]);
    }
    // brazo a lo largo de Y (pared del lado +X)
    hull() {
        translate([h, h + pared - brazo_L - pared, base_z]) cube([pared, brazo_L + pared, 0.01]);
        translate([h + chaflan, h + pared - brazo_L - pared, base_z + alto_guia - 0.01]) cube([pared - chaflan, brazo_L + pared, 0.01]);
    }
}

module ranuras() {  // ventilacion del Pi 5 bajo el cubo
    for (x = [-10, 0, 10]) translate([x - 2, -11, -1]) cube([4, 22, base_z + 2]);
}

module flecha() {   // texto grabado en el borde que va hacia el lidar (frente del carro)
    translate([0, ho + margen + extra_frente/2 - 1.6, base_z - 0.6]) linear_extrude(1)
        text("FRENTE", size = 3.2, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
}

difference() {
    union() {
        base();
        for (r = [0, 90, 180, 270]) rotate([0, 0, r]) polyhedron_L();
    }
    ranuras();
    flecha();
}
