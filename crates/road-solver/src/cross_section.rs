// SPDX-License-Identifier: AGPL-3.0-or-later

//! Sección transversal de la carretera: peralte, bombeo, arcén, cuneta, talud y muro.
//!
//! Todo lo que hay entre el eje de la calzada y el terreno natural se calcula aquí, sin mallas
//! de por medio, para que la carretera, su entorno y el terreno estampado usen exactamente las
//! mismas alturas: si el perfil se calculara dos veces con dos fórmulas distintas, el terreno
//! asomaría por debajo del talud o dejaría un escalón en la cuneta.

use crate::types::HighwayKind;

/// Caída del bombeo en recta: 2 % del eje a cada borde (Norma 3.1-IC, bombeo mínimo).
pub const CROWN_SLOPE: f64 = 0.02;

/// Gradiente máximo con el que se desarrolla el peralte a lo largo del eje (rad/m).
///
/// Con 3,5 m de semi-anchura, el borde exterior sube como mucho 0,63 % por metro, dentro del
/// límite de la Norma 3.1-IC para la transición del peralte (~0,7 %); un peralte del 8 % tarda
/// unos 45 m en desarrollarse, que es lo que mide la transición de una curva real.
pub const MAX_PERALTE_GRAD_RAD_PER_M: f64 = 0.0018;

/// Peralte (%) que la Norma 3.1-IC de Trazado asigna a una curva de radio `radius_m` en vía
/// interurbana: 8 % en los radios pequeños, bajando hasta el bombeo del 2 % en recta.
///
/// Los valores son los de la tabla de peralte de la norma para carreteras convencionales,
/// redondeados a 0,5 %; en radios de menos de 120 m la norma no pasa del 8 %.
pub fn peralte_percent_for_radius(radius_m: f64) -> f64 {
    if !radius_m.is_finite() || radius_m >= 2500.0 {
        2.0
    } else if radius_m >= 1500.0 {
        2.5
    } else if radius_m >= 1000.0 {
        3.0
    } else if radius_m >= 600.0 {
        4.0
    } else if radius_m >= 400.0 {
        5.0
    } else if radius_m >= 300.0 {
        6.0
    } else if radius_m >= 200.0 {
        7.0
    } else if radius_m >= 120.0 {
        7.5
    } else {
        8.0
    }
}

/// Ángulo de peralte (rad) de una sección con curvatura `curvature` (1/m), con el signo de la
/// curva: positivo baja el lado hacia el que gira la carretera, que es el interior.
///
/// Las calles urbanas no llevan peralte: la Norma 3.1-IC no lo pide y en el pueblo la calzada
/// se queda con su bombeo.
pub fn peralte_rad(curvature: f64, kind: HighwayKind) -> f64 {
    if kind.is_urban() || curvature.abs() < 1e-9 {
        return 0.0;
    }
    let radius = 1.0 / curvature.abs();
    let percent = peralte_percent_for_radius(radius);
    (percent / 100.0).atan() * curvature.signum()
}

/// Suaviza la serie de peraltes a lo largo del eje limitando el cambio por metro recorrido.
///
/// `distances` es la distancia acumulada de cada sección (m). Los dos barridos (ida y vuelta)
/// propagan el límite desde los extremos y la media de tres puntos quita el pico que deja el
/// límite en el borde de la curva; la media no vuelve a romper el límite porque es una
/// combinación convexa de vecinos que ya lo cumplían.
pub fn smooth_peralte(raw: &[f64], distances: &[f64], max_grad: f64) -> Vec<f64> {
    let n = raw.len();
    if n < 2 || distances.len() != n {
        return raw.to_vec();
    }
    // 1) Media móvil triangular sobre la distancia recorrida: la curvatura de una sección a otra
    //    tiñe de ruido el peralte y en una curva cerrada llega a cambiar de signo entre dos
    //    secciones consecutivas, y el límite de gradiente convertiría ese ruido en un peralte
    //    casi nulo.
    const WINDOW_M: f64 = 18.0;
    let mut averaged = vec![0.0; n];
    for i in 0..n {
        let mut first = i;
        while first > 0 && distances[i] - distances[first - 1] <= WINDOW_M {
            first -= 1;
        }
        let mut last = i;
        while last + 1 < n && distances[last + 1] - distances[i] <= WINDOW_M {
            last += 1;
        }
        let mut sum = 0.0;
        let mut weight = 0.0;
        for m in first..=last {
            let w = 1.0 - ((distances[m] - distances[i]).abs() / WINDOW_M).min(1.0);
            sum += raw[m] * w;
            weight += w;
        }
        averaged[i] = if weight > 1e-9 { sum / weight } else { raw[i] };
    }
    let mut out = averaged;
    for _ in 0..4 {
        for i in 1..n {
            let step = max_grad * (distances[i] - distances[i - 1]).abs().max(0.1);
            out[i] = out[i].clamp(out[i - 1] - step, out[i - 1] + step);
        }
        for i in (0..n - 1).rev() {
            let step = max_grad * (distances[i + 1] - distances[i]).abs().max(0.1);
            out[i] = out[i].clamp(out[i + 1] - step, out[i + 1] + step);
        }
    }
    if n >= 3 {
        let prev = out.clone();
        for i in 1..n - 1 {
            out[i] = 0.25 * prev[i - 1] + 0.5 * prev[i] + 0.25 * prev[i + 1];
        }
    }
    out
}

/// Altura del firme respecto al eje a `lat` metros de él (positivo hacia `perp()`), con bombeo y
/// peralte.
///
/// Con el peralte nulo la sección es la del bombeo: cae un 2 % del eje a los dos bordes (o a un
/// solo lado en una vía de un sentido). En cuanto el peralte supera el 2 % la sección pasa a ser
/// un plano inclinado; entre medias se interpola, que es el giro de la sección alrededor del eje
/// de una transición de peralte de verdad.
pub fn carriageway_offset(bank_rad: f64, oneway: bool, lat: f64) -> f64 {
    let tilt = bank_rad.tan();
    let u = (tilt.abs() / CROWN_SLOPE).min(1.0);
    let crown = if oneway || lat >= 0.0 {
        -CROWN_SLOPE
    } else {
        CROWN_SLOPE
    };
    lat * (crown * (1.0 - u) - tilt * u)
}

/// Pendiente del firme (`dy/dlat`) a `lat` metros del eje, con bombeo y peralte.
pub fn carriageway_slope(bank_rad: f64, oneway: bool, lat: f64) -> f64 {
    let tilt = bank_rad.tan();
    let u = (tilt.abs() / CROWN_SLOPE).min(1.0);
    let crown = if oneway || lat >= 0.0 {
        -CROWN_SLOPE
    } else {
        CROWN_SLOPE
    };
    crown * (1.0 - u) - tilt * u
}

/// Dónde arranca la cuneta, contada desde el borde exterior del arcén (m).
pub const DITCH_LIP_M: f64 = 0.35;

/// Media anchura de la cuneta triangular (m): 1,4 m de boca.
pub const DITCH_HALF_M: f64 = 0.7;

/// Desmonte a partir del cual la cuneta se pinta con grava (m).
///
/// Por debajo, la vaguada de pocos centímetros que deja el perfil se pinta con la hierba de la
/// ortofoto: en el llano de cultivo la hierba llega a ras del asfalto y una banda de grava de
/// metro y medio junto al firme es una franja marrón que en la foto no existe.
pub const DITCH_GRAVEL_CUT_M: f64 = 0.55;

/// Hundimiento (m) de una cuneta de `depth_m` de calado a `u` metros del borde del arcén.
///
/// Es la forma que comparten la malla del borde y el núcleo de superficie, que triangula el
/// mismo suelo: la V va con el labio redondeado y la pared de fuera enlaza con el talud, porque un
/// quiebro no se puede seguir con una malla y la cuerda corta la esquina.
pub fn ditch_offset(u: f64, depth_m: f64) -> f64 {
    if u <= 0.0 || depth_m <= 0.0 {
        return 0.0;
    }
    let lip = DITCH_LIP_M;
    let bottom = lip + DITCH_HALF_M;
    let far = bottom + DITCH_HALF_M;
    if u <= lip || u >= far {
        return 0.0;
    }
    if u < bottom {
        return -depth_m * smoothstep((u - lip) / DITCH_HALF_M);
    }
    // Hermite de (fondo, pendiente 0) a (labio de fuera, pendiente 1).
    let t = (u - bottom) / DITCH_HALF_M;
    let h01 = -2.0 * t * t * t + 3.0 * t * t;
    let h11 = t * t * t - t * t;
    -depth_m * (1.0 - h01) + DITCH_HALF_M * h11
}

/// Calado (m) de la cuneta de una sección con `dh` metros de terreno por encima del arcén.
///
/// Una carretera real lleva cuneta en el llano y en desmonte: el agua tiene que salir del firme.
/// En un terraplén no la lleva, porque el agua se va por el talud. `full_depth_m` es el calado de
/// la configuración; en el llano se queda en tres cuartos para no abrir una zanja donde la carretera
/// real deja una vaguada.
pub fn ditch_depth_for_section(dh: f64, full_depth_m: f64) -> f64 {
    if !(full_depth_m > 0.0) {
        return 0.0;
    }
    let on = smoothstep((dh + 0.10) / 0.10);
    let shallow = full_depth_m * 0.76;
    let depth = shallow + (full_depth_m - shallow) * smoothstep((dh - 0.05) / 0.35);
    on * depth
}

/// Perfil del borde de la carretera: del borde exterior del arcén al terreno natural.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VergeConfig {
    /// Profundidad de la cuneta (m).
    pub ditch_depth_m: f64,
    /// Talud de desmonte en altura por metro horizontal (1,0 = 1H:1V).
    pub cut_slope: f64,
    /// Talud de desmonte en roca, más vertical (2,0 = 1H:2V).
    pub deep_cut_slope: f64,
    /// Altura de desmonte a partir de la cual se considera roca (m).
    pub deep_cut_m: f64,
    /// Talud de terraplén en altura por metro horizontal (0,667 = 3H:2V).
    pub fill_slope: f64,
    /// Anchura del terreno llano, a la cota del firme, antes de que arranque el talud de
    /// terraplén (m). Es la franja donde se apoyan las señales y por la que sale el agua del
    /// firme; sin ella el borde del arcén es ya la cabeza del talud. Tiene que valer lo mismo que
    /// `HeightConfig::fill_berm_m`, que es quien dibuja la sección.
    pub fill_berm_m: f64,
    /// Caída del terreno llano junto al arcén (m/m).
    pub flat_slope: f64,
    /// Altura mínima de desmonte para que la cara se pinte como roca (m).
    pub rock_min_height_m: f64,
    /// Pendiente mínima de la cara de desmonte para considerarla roca (altura por metro).
    /// 0,9 son unos 42°, el límite práctico de un talud de tierra que se sostiene.
    pub rock_min_slope: f64,
    /// Desmonte máximo que retiene un muro: por encima, talud (m).
    pub wall_cut_m: f64,
    /// Diferencia mínima para levantar un muro; por debajo, talud normal (m).
    pub wall_min_m: f64,
}

impl Default for VergeConfig {
    fn default() -> Self {
        Self {
            ditch_depth_m: 0.42,
            cut_slope: 1.0,
            deep_cut_slope: 2.0,
            deep_cut_m: 4.0,
            fill_slope: 2.0 / 3.0,
            fill_berm_m: 1.5,
            flat_slope: 0.08,
            rock_min_height_m: 1.5,
            rock_min_slope: 0.9,
            wall_cut_m: 6.0,
            // Un muro de contención aguanta desmontes de cinco o seis metros; por debajo, el
            // talud ocupa tan poco que el muro solo añade una pared continua y falsa a lo largo
            // de la carretera (era lo que salía en la ladera: 2,7 km de muro de 1,5 m).
            wall_min_m: 5.0,
        }
    }
}

/// Una sección del borde: lo que hay que hacer entre el arcén y el terreno natural.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VergeSection {
    /// Altura del borde exterior del arcén.
    pub shoulder_y: f64,
    /// Altura del terreno natural en ese mismo borde.
    pub ground_y: f64,
    /// Profundidad de la cuneta en esta sección (0 = sin cuneta).
    pub ditch_depth_m: f64,
    /// Pendiente del talud: positiva sube (desmonte), negativa baja (terraplén).
    pub slope: f64,
    /// Talud de desmonte de la configuración, para decidir el perfil punto a punto.
    pub cut_slope: f64,
    /// Talud de terraplén de la configuración, para decidir el perfil punto a punto.
    pub fill_slope: f64,
    /// Altura mínima de desmonte para pintar la cara como roca (m).
    pub rock_min_height_m: f64,
    /// Pendiente mínima de la cara para pintarla como roca (altura por metro).
    pub rock_min_slope: f64,
    /// Muro de contención vertical en vez de talud.
    pub wall: bool,
}

fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn smooth_min(a: f64, b: f64, k: f64) -> f64 {
    if k <= 1e-6 {
        return a.min(b);
    }
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - 0.25 * k * h * h
}

fn smooth_max(a: f64, b: f64, k: f64) -> f64 {
    if k <= 1e-6 {
        return a.max(b);
    }
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.max(b) + 0.25 * k * h * h
}

impl VergeSection {
    /// Clasifica el borde a partir de la altura del arcén y de la del terreno en ese punto.
    ///
    /// `ditch_allowed` apaga la cuneta en las vías urbanas y en los puentes y túneles, donde no
    /// hay talud que drenar.
    pub fn new(shoulder_y: f64, ground_y: f64, ditch_allowed: bool, cfg: &VergeConfig) -> Self {
        let dh = ground_y - shoulder_y;
        // Un muro solo tiene sentido para un desmonte pequeño que se retiene de una vez. Los
        // terraplenes son relleno de tierra y los desmontes grandes piden talud; con la regla
        // anterior el muro salía de decenas de metros y colgaba el terreno de detrás.
        let wall = dh > cfg.wall_min_m && dh <= cfg.wall_cut_m;
        // Smooth transition from earth cut_slope to steeper rock deep_cut_slope.
        let rock_t = smoothstep((dh - (cfg.deep_cut_m - 1.0)) / 2.0);
        let cut_slope = cfg.cut_slope + (cfg.deep_cut_slope - cfg.cut_slope) * rock_t;
        let slope = if wall {
            0.0
        } else if dh >= 0.0 {
            let cut_t = smoothstep((dh - 0.05) / 0.45);
            -cfg.flat_slope + (cut_slope + cfg.flat_slope) * cut_t
        } else {
            let fill_t = smoothstep((-dh - 0.05) / 0.45);
            -cfg.flat_slope + (-cfg.fill_slope + cfg.flat_slope) * fill_t
        };
        let ditch_depth_m = if ditch_allowed && !wall {
            ditch_depth_for_section(dh, cfg.ditch_depth_m)
        } else {
            0.0
        };
        Self {
            shoulder_y,
            ground_y,
            ditch_depth_m,
            slope,
            cut_slope,
            fill_slope: cfg.fill_slope,
            rock_min_height_m: cfg.rock_min_height_m,
            rock_min_slope: cfg.rock_min_slope,
            wall,
        }
    }

    /// ¿La cara de este borde es roca? Un desmonte de metro y medio o más con el talud de tierra
    /// pasado (más de unos 42°) es una pared de arenisca; por debajo, la tierra aguanta.
    pub fn is_rock_face(&self) -> bool {
        !self.wall
            && self.ground_y - self.shoulder_y >= self.rock_min_height_m
            && self.slope >= self.rock_min_slope
    }

    /// Hundimiento de la cuneta a `u` metros del borde del arcén, sin el talud.
    ///
    /// La V va con el labio redondeado y la pared de fuera enlaza con el talud a la misma
    /// pendiente (1:1): un quiebro no se puede seguir con una malla de terreno, la cuerda corta
    /// la esquina y ahí salen las cuñas que se veían sobre el terreno.
    fn ditch_offset(&self, u: f64) -> f64 {
        ditch_offset(u, self.ditch_depth_m)
    }

    /// Distancia a la que arranca el talud propiamente dicho, pasado el fondo de la cuneta.
    fn slope_start_m() -> f64 {
        DITCH_LIP_M + 2.0 * DITCH_HALF_M
    }

    /// Metros de talud recorridos a `u` del borde: sin cuneta el talud nace en el arcén.
    ///
    /// El talud sube 1:1 desde el borde exterior de la cuneta, que llega ahí con esa misma
    /// pendiente: el perfil no tiene quiebro en el pie.
    fn slope_beyond(&self, u: f64) -> f64 {
        let start = if self.ditch_depth_m > 0.0 {
            Self::slope_start_m()
        } else {
            0.0
        };
        (u - start).max(0.0)
    }

    /// Maximum vertical fillet radius (m) scaling with cut/fill height and slope steepness.
    pub(crate) fn fillet_max_radius_m(&self) -> f64 {
        let dh = (self.ground_y - self.shoulder_y).abs();
        (dh * 0.15 * self.slope.abs().max(1.0)).clamp(0.15, 1.35)
    }

    /// Vertical fillet radius (m) where the projected talud rounds into the natural hillside.
    fn fillet_radius_m(&self, u: f64) -> f64 {
        let u_start = if self.ditch_depth_m > 0.0 {
            Self::slope_start_m()
        } else {
            0.0
        };
        if u <= u_start {
            return 0.0;
        }
        self.fillet_max_radius_m() * smoothstep((u - u_start) / 0.6)
    }

    /// Altura del perfil a `u` metros por fuera del borde exterior del arcén, relativa al arcén.
    ///
    /// No baja al terreno natural: de eso se encarga quien compara con él (la malla del talud
    /// camina hasta cortarlo y el terreno se queda por debajo del perfil).
    pub fn profile_offset(&self, u: f64) -> f64 {
        if u <= 0.0 || self.wall {
            return 0.0;
        }
        self.ditch_offset(u) + self.slope * self.slope_beyond(u)
    }

    /// Clasifica la sección midiendo el terreno un par de metros más allá del arcén: pegado al
    /// borde el terreno todavía está allanado y no dice nada del desmonte o del terraplén que
    /// arranca detrás.
    pub fn from_ground(
        shoulder_y: f64,
        ground_at: impl Fn(f64) -> f64,
        ditch_allowed: bool,
        cfg: &VergeConfig,
    ) -> Self {
        // Manda el terreno pegado al arcén. Elegir el máximo entre 2 y 6 m convertía en
        // desmonte cualquier lado con una loma al otro extremo de la franja, y el muro o el
        // talud se levantaban donde no había corte (la ladera de la prueba: 2,7 km de muro).
        let near = ground_at(2.0);
        let far = ground_at(6.0);
        let t = smoothstep(((near - shoulder_y).abs() - 0.10) / 0.30);
        let ground_y = far + (near - far) * t;
        let mut section = Self::new(shoulder_y, ground_y, ditch_allowed, cfg);
        // Only raise a retaining wall when the cut is actually right behind the shoulder.
        if section.wall && near - shoulder_y <= cfg.wall_min_m {
            let mut no_wall_cfg = *cfg;
            no_wall_cfg.wall_cut_m = -1.0;
            section = Self::new(shoulder_y, ground_y, ditch_allowed, &no_wall_cfg);
        }
        section
    }

    /// Altura del perfil en coordenadas del mundo a `u` metros del borde del arcén.
    pub fn profile_y(&self, u: f64) -> f64 {
        self.shoulder_y + self.profile_offset(u)
    }

    /// Profile height smoothly rounded into `natural_y` so the crest of a cut or toe of an
    /// embankment meets the hillside without a sharp crease.
    pub fn blended_profile_y(&self, u: f64, natural_y: f64) -> f64 {
        let proj = self.profile_y(u);
        if self.wall || u <= 0.0 {
            return proj;
        }
        let u_start = if self.ditch_depth_m > 0.0 {
            Self::slope_start_m()
        } else {
            0.0
        };
        if u <= u_start {
            return proj;
        }
        let k = self.fillet_radius_m(u);
        if self.slope > 0.0 {
            smooth_min(proj, natural_y, k)
        } else if self.slope < -0.15 || natural_y < proj {
            smooth_max(proj, natural_y, k)
        } else {
            smooth_min(proj, natural_y, k * 0.5)
        }
    }

    /// Cuánto se hunde el terreno por debajo del perfil en `u`.
    ///
    /// Bajo la cuneta el terreno va por debajo del perfil para que la cuerda entre dos vértices de
    /// la rejilla no tape el diente; con la rejilla afinada a un metro junto al arcén basta un
    /// palmo, y hundirlo más dejaba un pozo de nueve decímetros bajo una cuneta de cuarenta: el
    /// terreno es superficie física y el coche caía en una zanja que no se ve. El hundimiento
    /// arranca en cero en el borde del arcén para que no haya escalón entre el arcén y el terreno.
    /// En cuanto empieza el talud el terreno va pegado al perfil: si se hunde también ahí, la cara
    /// del talud queda colgada sobre el hueco (las cuchillas que se veían sobre el terreno).
    pub fn terrain_margin(&self, u: f64) -> f64 {
        const M_NEAR: f64 = 0.35;
        const M_FAR: f64 = 0.02;
        if u <= 0.0 {
            return 0.0;
        }
        if self.ditch_depth_m <= 0.0 {
            return M_FAR;
        }
        let u_far = DITCH_LIP_M + 2.0 * DITCH_HALF_M;
        if u >= u_far {
            return M_FAR;
        }
        let near = M_NEAR * smoothstep(u / 0.35);
        near + (M_FAR - near) * smoothstep((u - (u_far - 0.9)) / 0.9)
    }

    /// Altura a la que tiene que quedar el terreno en `u`, mirando el terreno natural en ese
    /// mismo punto y no solo el del borde de la franja.
    ///
    /// La clasificación de `new` decide qué cara del talud dibuja la malla, pero no puede mandar
    /// en cada vértice del terreno: en una ladera con una vaguada, a dos metros del arcén el
    /// terreno ya está por debajo de la calzada aunque seis metros más allá suba. Si se aplicaba
    /// el desmonte a toda la franja, el terreno caía en vertical desde el borde (el muro o el
    /// plano que salía de la nada). Aquí se elige punto a punto: si el terreno está por encima
    /// del arcén se excava hasta el talud de desmonte; si está por debajo, se rellena hasta el
    /// de terraplén; si cae entre los dos, se queda como está.
    pub fn terrain_y(&self, u: f64, natural_y: f64) -> f64 {
        if self.wall {
            // Keep the stitched terrain below shoulder height right up to the wall face so no
            // triangle bridges in front of the wall onto the carriageway or shoulder.
            let wall_t = smoothstep((u - 0.4) / 1.0);
            let base_y = (self.shoulder_y - 0.12).min(natural_y);
            return base_y + (natural_y - base_y) * wall_t;
        }
        let ditch = self.ditch_offset(u);
        let beyond = self.slope_beyond(u);
        let margin = self.terrain_margin(u);
        let k = self.fillet_radius_m(u);
        if natural_y >= self.shoulder_y {
            let cut = self.shoulder_y + ditch + self.cut_slope * beyond;
            smooth_min(cut - margin, natural_y, k)
        } else {
            let fill = self.shoulder_y + ditch - self.fill_slope * beyond;
            smooth_max(fill - margin, natural_y, k)
        }
    }

    /// Distancia a la que el perfil corta el terreno natural, caminando desde el arcén.
    ///
    /// `ground` devuelve la altura del terreno natural a `u` metros del borde del arcén.
    ///
    /// Manda el **último** corte, no el primero: junto al arcén el terreno puede hundirse un
    /// palmo (un terraplén que arranca) y el perfil lo cruza de vuelta enseguida; quedarse con
    /// ese primer cruce dejaba el borde sin cuneta ni talud y el terreno en carne viva.
    pub fn reach(&self, ground: impl Fn(f64) -> f64, max_reach: f64) -> f64 {
        if self.wall {
            return 0.0;
        }
        let step = 0.5;
        let last = (max_reach / step).ceil().max(1.0) as usize;
        let hits = |u: f64| -> bool {
            let y = self.profile_y(u);
            let g = ground(u);
            if self.slope > 0.0 {
                y >= g
            } else {
                y <= g
            }
        };
        let at = |i: usize| (i as f64 * step).min(max_reach);
        let mut start: Option<usize> = None;
        for i in (0..=last).rev() {
            if hits(at(i)) {
                start = Some(i);
            } else {
                break;
            }
        }
        let Some(i) = start else {
            return max_reach;
        };
        let hi = at(i);
        if i == 0 {
            return 0.0;
        }
        let mut lo = at(i - 1);
        let mut hi = hi;
        for _ in 0..6 {
            let mid = 0.5 * (lo + hi);
            if hits(mid) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        hi
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_two_way_road_drains_two_percent_to_both_edges() {
        let hw = 3.5;
        assert!((carriageway_offset(0.0, false, 0.0)).abs() < 1e-12);
        assert!((carriageway_offset(0.0, false, hw) + 0.02 * hw).abs() < 1e-12);
        assert!((carriageway_offset(0.0, false, -hw) + 0.02 * hw).abs() < 1e-12);
    }

    #[test]
    fn one_way_road_drains_to_one_side_only() {
        let hw = 3.0;
        let left = carriageway_offset(0.0, true, -hw);
        let right = carriageway_offset(0.0, true, hw);
        assert!(left > 0.0, "el lado alto de una vía de un sentido queda alto");
        assert!((left - 0.02 * hw).abs() < 1e-12);
        assert!((right + 0.02 * hw).abs() < 1e-12);
    }

    #[test]
    fn full_peralte_turns_the_section_into_a_single_plane() {
        let bank = (0.08_f64).atan();
        let hw = 3.5;
        let high = carriageway_offset(bank, false, -hw);
        let low = carriageway_offset(bank, false, hw);
        assert!((high - 0.08 * hw).abs() < 1e-9);
        assert!((low + 0.08 * hw).abs() < 1e-9);
        // Un plano: la pendiente es la misma en los dos lados.
        assert!((carriageway_slope(bank, false, -hw) + 0.08).abs() < 1e-9);
        assert!((carriageway_slope(bank, false, hw) + 0.08).abs() < 1e-9);
    }

    #[test]
    fn peralte_table_gives_eight_percent_in_tight_curves_and_crown_in_straights() {
        assert_eq!(peralte_percent_for_radius(50.0), 8.0);
        assert_eq!(peralte_percent_for_radius(150.0), 7.5);
        assert_eq!(peralte_percent_for_radius(250.0), 7.0);
        assert_eq!(peralte_percent_for_radius(500.0), 5.0);
        assert_eq!(peralte_percent_for_radius(800.0), 4.0);
        assert_eq!(peralte_percent_for_radius(5000.0), 2.0);
        assert_eq!(peralte_percent_for_radius(f64::INFINITY), 2.0);
    }

    #[test]
    fn urban_streets_do_not_bank() {
        let curve = 1.0 / 60.0;
        assert_eq!(peralte_rad(curve, HighwayKind::Residential), 0.0);
        assert!(peralte_rad(curve, HighwayKind::Secondary) > 0.07);
        assert!(peralte_rad(-curve, HighwayKind::Secondary) < -0.07);
    }

    #[test]
    fn peralte_transition_never_jumps_between_consecutive_sections() {
        // Recta, curva de 60 m y otra vez recta, con secciones cada 4 m.
        let mut raw = Vec::new();
        for i in 0..200 {
            let s = i as f64 * 4.0;
            let curv = if (120.0..260.0).contains(&s) { 1.0 / 60.0 } else { 0.0 };
            raw.push(peralte_rad(curv, HighwayKind::Secondary));
        }
        let distances: Vec<f64> = (0..200).map(|i| i as f64 * 4.0).collect();
        let smooth = smooth_peralte(&raw, &distances, MAX_PERALTE_GRAD_RAD_PER_M);
        let mut max_jump = 0.0_f64;
        for i in 1..smooth.len() {
            max_jump = max_jump.max((smooth[i] - smooth[i - 1]).abs());
        }
        assert!(
            max_jump <= MAX_PERALTE_GRAD_RAD_PER_M * 4.0 + 1e-12,
            "salto de {max_jump} rad entre secciones consecutivas"
        );
        assert!(
            smooth.iter().cloned().fold(0.0_f64, f64::max) > 0.05,
            "la curva de 140 m tiene que conservar peralte tras suavizar"
        );
    }

    #[test]
    fn a_noisy_section_to_section_curvature_does_not_kill_the_peralte() {
        // Curvatura real de una curva cerrada con el ruido típico del cálculo sección a sección:
        // el signo salta en mitad de la curva y la tabla ya está en el tope del 8 %.
        let mut raw = Vec::new();
        for i in 0..60 {
            let inside = (10..50).contains(&i);
            let noisy = if i % 7 == 0 { -1.0 } else { 1.0 };
            raw.push(if inside { noisy * 0.0798 } else { 0.0 });
        }
        let distances: Vec<f64> = (0..60).map(|i| i as f64 * 4.0).collect();
        let smooth = smooth_peralte(&raw, &distances, MAX_PERALTE_GRAD_RAD_PER_M);
        let peak = smooth.iter().cloned().fold(0.0_f64, f64::max);
        assert!(
            peak > 0.05,
            "una curva de 160 m tiene que conservar peralte pese al ruido, y se queda en {peak:.3}"
        );
    }

    #[test]
    fn a_flat_rural_verge_drains_into_a_grass_swale_and_a_fill_has_none() {
        // El llano de cultivo lleva cuneta, pero de hierba: el perfil del campo tiene que dejar
        // salir el agua del firme y solo el desmonte de verdad abre una cuneta de grava.
        let cfg = VergeConfig::default();
        let flat = VergeSection::new(100.0, 100.0, true, &cfg);
        assert!(
            (0.3..0.4).contains(&flat.ditch_depth_m),
            "un perfil llano abre una cuneta de 0,3-0,4 m: {:.3}",
            flat.ditch_depth_m
        );
        assert!(
            flat.ground_y - flat.shoulder_y < DITCH_GRAVEL_CUT_M,
            "en el llano la cuneta va con la hierba de la ortofoto, no con grava"
        );
        for dh in [0.05, 0.2, 0.4] {
            let section = VergeSection::new(100.0, 100.0 + dh, true, &cfg);
            assert!(
                section.ditch_depth_m > 0.3 && section.ditch_depth_m <= cfg.ditch_depth_m + 1e-9,
                "un desmonte de {dh} m deja una cuneta de 0,3-0,42 m: {:.3}",
                section.ditch_depth_m
            );
            assert!(
                dh < DITCH_GRAVEL_CUT_M,
                "la prueba tiene que quedarse por debajo del umbral de grava"
            );
        }
        // En un terraplén no hay cuneta: el agua se va por el talud.
        let fill = VergeSection::new(100.0, 99.5, true, &cfg);
        assert_eq!(fill.ditch_depth_m, 0.0, "un terraplén no lleva cuneta");
        let cut = VergeSection::new(100.0, 101.0, true, &cfg);
        assert!(cut.ditch_depth_m > 0.38, "un metro de desmonte sí abre cuneta");
        assert!(
            cut.ground_y - cut.shoulder_y >= DITCH_GRAVEL_CUT_M,
            "un metro de desmonte ya lleva la cuneta de grava"
        );
    }

    #[test]
    fn a_steep_cut_deeper_than_a_metre_and_a_half_is_a_rock_face() {
        let cfg = VergeConfig::default();
        let sixty = VergeConfig {
            cut_slope: 1.73,
            ..cfg
        };
        let steep_cut = VergeSection::new(100.0, 103.0, true, &sixty);
        assert!(
            steep_cut.is_rock_face(),
            "un desmonte de 60° y 3 m es roca"
        );
        let twenty = VergeConfig {
            cut_slope: 0.36,
            ..cfg
        };
        let soft_cut = VergeSection::new(100.0, 103.0, true, &twenty);
        assert!(
            !soft_cut.is_rock_face(),
            "un desmonte de 20° sigue siendo tierra"
        );
        let low_rock = VergeSection::new(100.0, 101.0, true, &sixty);
        assert!(
            !low_rock.is_rock_face(),
            "un metro de roca no llega al metro y medio"
        );
        let flat = VergeSection::new(100.0, 99.0, true, &cfg);
        assert!(!flat.is_rock_face(), "un terraplén no es roca");
    }

    #[test]
    fn cut_gets_a_ditch_and_a_slope_that_meets_the_ground() {
        let cfg = VergeConfig::default();
        let section = VergeSection::new(100.0, 102.0, true, &cfg);
        assert!(section.ditch_depth_m > 0.3, "cuneta en desmonte");
        assert!(section.slope > 0.0, "el desmonte sube");
        assert!(section.profile_offset(DITCH_LIP_M + DITCH_HALF_M) < -0.3);
        // El perfil sube en línea recta desde el labio exterior y corta el terreno.
        let reach = section.reach(|u| 100.0 + 0.5 * u, 30.0);
        assert!((section.profile_y(reach) - (100.0 + 0.5 * reach)).abs() < 1.0);
    }

    #[test]
    fn fill_has_no_ditch_and_descends_to_the_ground() {
        let cfg = VergeConfig::default();
        // 8 m de terraplén: por encima del muro máximo toca talud 3H:2V.
        let section = VergeSection::new(100.0, 92.0, true, &cfg);
        assert!(!section.wall);
        assert_eq!(section.ditch_depth_m, 0.0);
        assert!(section.slope < 0.0);
        let reach = section.reach(|_| 92.0, 30.0);
        assert!((reach - 12.0).abs() < 1.0, "3H:2V baja 8 m en 12 m: {reach}");
    }

    #[test]
    fn deep_cut_becomes_a_slope_that_reaches_the_ground() {
        let cfg = VergeConfig::default();
        // 12 m de desmonte no caben en un muro: el talud de roca sube hasta el monte.
        let section = VergeSection::new(100.0, 112.0, true, &cfg);
        assert!(!section.wall);
        assert_eq!(section.slope, cfg.deep_cut_slope);
        let reach = section.reach(|u| 100.0 + u, 60.0);
        assert!((reach - 3.9).abs() < 1.0, "2H:1V corta un talud 1H:1V en ~4 m: {reach}");
    }

    #[test]
    fn a_moderate_cut_is_retained_by_a_wall_no_taller_than_the_limit() {
        let cfg = VergeConfig::default();
        let section = VergeSection::new(100.0, 105.5, true, &cfg);
        assert!(section.wall);
        assert!(5.5 <= cfg.wall_cut_m, "el muro no puede pasar del máximo");
        assert!(5.5 > cfg.wall_min_m, "por debajo del mínimo toca talud");
    }

    #[test]
    fn terrain_stays_under_the_profile_but_never_above_the_natural_ground() {
        let cfg = VergeConfig::default();
        let section = VergeSection::new(100.0, 101.0, true, &cfg);
        assert!(!section.wall);
        for i in 0..40 {
            let u = i as f64 * 0.25;
            let natural = 100.0 + 0.5 * u;
            let y = section.terrain_y(u, natural);
            assert!(y <= natural + 1e-12);
            assert!(y <= section.profile_y(u) + 1e-12);
        }
    }

    #[test]
    fn the_emitted_terrain_never_hangs_more_than_five_centimetres_below_the_talud() {
        // El terreno se estampa bajo el perfil para que el talud sea la cara que se ve. Si se
        // hunde más que unos centímetros a lo largo del talud, la cara queda colgada sobre un
        // hueco: eran las cuchillas que se veían sobre el terreno.
        let cfg = VergeConfig::default();
        for cut in [false, true] {
            let ground = if cut { 103.0 } else { 96.0 };
            let section = VergeSection::new(100.0, ground, true, &cfg);
            // Desde el pie del talud: bajo la cuneta el terreno se hunde a propósito (la tapa el
            // desagüe de grava).
            let mut u = DITCH_LIP_M + 2.0 * DITCH_HALF_M;
            while u <= 30.0 {
                let natural = 100.0 + (ground - 100.0) * (u / 30.0);
                let talud = section.blended_profile_y(u, natural);
                let terreno = section.terrain_y(u, natural);
                assert!(
                    talud - terreno <= 0.05,
                    "el terreno queda {:.3} m bajo el talud en u={u:.2} (desmonte={cut})",
                    talud - terreno
                );
                u += 0.05;
            }
        }
    }

    #[test]
    fn a_fill_raises_the_terrain_to_the_embankment_instead_of_hanging_the_road() {
        let cfg = VergeConfig::default();
        let section = VergeSection::new(100.0, 92.0, true, &cfg);
        let natural = 92.0;
        // Justo bajo el arcén el terreno se sube al perfil del terraplén.
        let y = section.terrain_y(1.0, natural);
        assert!(y > natural + 1.0, "el relleno tiene que rellenar: {y}");
        assert!((y - (section.profile_y(1.0) - section.terrain_margin(1.0))).abs() < 1e-9);
        // Pasado el pie del talud manda el terreno natural.
        let far = section.terrain_y(30.0, natural);
        assert!((far - natural).abs() < 1e-9);
    }
}

