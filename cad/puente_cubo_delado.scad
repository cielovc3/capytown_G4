// Puente porta-cubo para el carrito MicroROS-Pi5 (G4, CapyTown) - v2
// Bandeja embudo SOBRE el lidar; patas a los costados de la tapa (deja libres rejillas y cables).
// Medidas en mm. Origen: centro del lidar, Z = 0 en la tapa blanca. +Y = hacia el FRENTE del carro.

cubo        = 30;    // cubo de 3 cm
holgura     = 0.75;  // por lado
ancho_tapa  = 88;    // tapa blanca, izquierda-derecha
alto_lidar  = 40;    // de la tapa a lo mas alto del lidar
libre_lidar = 6;     // espacio entre el lidar y la bandeja
escalon     = 13;    // de la tapa al escalon de la carcasa (la falda no debe llegar ahi)
falda       = 8;     // cuanto bajan las paredes por fuera de la tapa (centra el puente)
juego_lat   = 0.75;  // espacio por lado entre la falda y la tapa
pared       = 3;     // grosor de patas y piso
alto_embudo = 15;    // profundidad del embudo
pared_emb   = 2;     // grosor del embudo
largo       = 2*(cubo/2 + holgura + 15 + 2*1.41);  // largo = boca del embudo (asi se imprime de costado SIN soportes)
pie         = 12;    // ancho de los pies que se apoyan en la tapa (cinta doble faz)

h_fondo = cubo/2 + holgura;                   // medio fondo del embudo (15.75)
h_boca  = h_fondo + alto_embudo;              // medio boca (45 grados)
z_piso  = alto_lidar + libre_lidar;           // parte de abajo del piso del puente
x_in    = ancho_tapa/2 + juego_lat;           // cara interior de las faldas
x_out   = x_in + pared;

module piso() {
    translate([-x_out, -largo/2, z_piso]) cube([2*x_out, largo, pared]);
}

module embudo() {
    z0 = z_piso + pared;
    difference() {
        hull() {
            translate([-(h_fondo + pared_emb), -(h_fondo + pared_emb), z0]) cube([2*(h_fondo + pared_emb), 2*(h_fondo + pared_emb), 0.01]);
            translate([-(h_boca + pared_emb*1.41), -(h_boca + pared_emb*1.41), z0 + alto_embudo - 0.01]) cube([2*(h_boca + pared_emb*1.41), 2*(h_boca + pared_emb*1.41), 0.01]);
        }
        hull() {
            translate([-h_fondo, -h_fondo, z0]) cube([2*h_fondo, 2*h_fondo, 0.01]);
            translate([-h_boca, -h_boca, z0 + alto_embudo]) cube([2*h_boca, 2*h_boca, 0.02]);
        }
    }
}

module pata(lado) {   // lado = +1 derecha, -1 izquierda
    // pared vertical por fuera de la tapa: de la falda (z = -falda) hasta el piso del puente
    translate([lado > 0 ? x_in : -x_out, -largo/2, -falda]) cube([pared, largo, z_piso + falda + 0.01]);
    // pie que se apoya sobre la tapa (hacia adentro)
    translate([lado > 0 ? x_in - pie : -x_in, -largo/2, 0]) cube([pie + 0.01, largo, pared]);
    // refuerzo diagonal pata-piso
    hull() {
        translate([lado > 0 ? x_in - 0.01 : -x_in, -largo/2, z_piso - 8]) cube([0.01, largo, 8]);
        translate([lado > 0 ? x_in - 8 : -x_in + 8 - 0.01, -largo/2, z_piso - 0.01]) cube([0.01, largo, 0.01]);
    }
}

union() { piso(); embudo(); pata(1); pata(-1); }
echo(str("alto total sobre la tapa: ", z_piso + pared + alto_embudo, " mm; ancho total: ", 2*x_out, " mm"));
echo(str("boca del embudo: ", 2*h_boca, " mm; fondo: ", 2*h_fondo, " mm"));
