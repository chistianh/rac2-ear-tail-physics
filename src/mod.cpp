// SPDX-License-Identifier: GPL-3.0-or-later
//
// Físicas de orejas y cola — Ratchet & Clank 2: Going Commando (PAL y NTSC-U).
//
// FASE 1: inercia, al estilo de KawaiPhysics. Cada cadena (oreja izquierda 41-43, oreja derecha
// 44-46, cola 104-110) es una fila de partículas en el mundo: la primera va pegada a su hueso, las
// demás siguen su sitio de reposo con un muelle (rigidez), pierden velocidad (amortiguación) y
// guardan el largo de cada hueso. Cuando Ratchet arranca, frena, gira o salta, las partículas se
// quedan atrás y rebotan; el mod convierte la diferencia en giros de los huesos que se suman a la
// animación del juego (hero_set_joints). Solo se ve: el juego no se entera.
//
// La pose de reposo sale de moby_0.glb, el modelo de Ratchet que el extractor sacó del disco del
// jugador (port/<versión>/level_NN/mobys). El mod no lleva ningún dato del juego.
//
// El SDK no da dónde están los huesos de Ratchet al dibujarlo (moby_joint_frame falla con el
// héroe), así que el mod lee de la memoria del juego los giros de su animación en cada tick (como
// el port para dibujarlo) y monta con ellos el esqueleto; el cuerpo lo pone hero_pose (posición,
// giro y escala).
//
// Variables de entorno para las pruebas por script (después serán un archivo de ajustes):
//   ET_EAR_STIFF / ET_EAR_TIP / ET_EAR_DAMP / ET_EAR_MAX / ET_EAR_GAIN   orejas: rigidez de la base
//        y de la punta, amortiguación (0 a 1 por tick), grados como mucho en la base (la punta, el
//        60 %) e inercia exagerada (0,045 / 0,20 / 0,14 / 60 / x2)
//   ET_TAIL_STIFF / ET_TAIL_TIP / ET_TAIL_DAMP / ET_TAIL_MAX / ET_TAIL_GAIN   la cola
//        (0,035 / 0,12 / 0,18 / 45 / x1,7)
//   ET_PUSH=x,y,z   empujón fijo en los ejes de Ratchet (delante, izquierda, arriba), unidades/s²:
//                   para comprobar hacia dónde gira cada cosa (y la base del viento de la fase 2)
//   ET_PUSH_FROM / ET_PUSH_TO   ticks en que va el empujón
//   ET_LOG=1   registro cada 5 ticks (2: y la cola)          ET_OFF=1   simula pero no gira nada
//   ET_NO_SCENES=1   sin físicas en las cinemáticas      ET_SCENE=1 / ET_TRANS=1   sondas de escenas
//   ET_HERO=189E20   otra dirección del héroe (en hexadecimal), para probar la comprobación
//
// 0.3.0: también en las cinemáticas del motor del juego (las de vídeo no tienen nada que mover).
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "openrac/mod.hpp"

namespace {

using gaddr = uint32_t;

// El héroe en cada disco: su moby (+0x2290) es g_pHeroMoby, 0x0018C0B0 en los dos NTSC-U (1.01 y
// 2.00: games/rac2/ntsc/symbol_addrs/usa*/symbol_addrs.txt de OpenRAC) y 0x0018C130 en PAL. El
// resto de lo que lee el mod (el moby, su clase, sus fotogramas) es el mismo código en todos.
gaddr s_hero = 0;
std::string s_version = "pal";  // la carpeta port/<versión> del modelo de Ratchet
constexpr uint32_t k_moby = 0x2290u;       // su moby
constexpr float k_deg = 3.14159265f / 180.0f;
constexpr float k_dt = 1.0f / 50.0f;  // un tick PAL
constexpr int k_joints = 111;

openrac::Mod* s_mod = nullptr;
uint32_t s_tick = 0;
int s_verbose = 0;  // 1: cada 5 ticks; 2: y las partículas de la cola
bool s_off = false;
bool s_scenes = true;  // las físicas también en las cinemáticas del motor (ET_NO_SCENES=1 las quita)

void log(const char* fmt, ...) {
    char text[512];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(text, sizeof text, fmt, args);
    va_end(args);
    s_mod->info(std::string("orejas: ") + text);
}

float env_float(const char* name, float fallback) {
    const char* text = std::getenv(name);
    return text != nullptr && *text ? static_cast<float>(std::atof(text)) : fallback;
}

// ---------------------------------------------------------------------------------------------
// Vectores y cuaterniones (x, y, z, w; los de siempre, Hamilton)
// ---------------------------------------------------------------------------------------------

struct V3 {
    float x = 0, y = 0, z = 0;
};
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
float length(V3 a) { return std::sqrt(dot(a, a)); }
V3 normalized(V3 a) {
    const float l = length(a);
    return l > 1e-8f ? a * (1.0f / l) : V3{1, 0, 0};
}

struct Quat {
    float x = 0, y = 0, z = 0, w = 1;
};
Quat mul(const Quat& a, const Quat& b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
Quat conj(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }
V3 rotate(const Quat& q, V3 v) {
    const V3 u{q.x, q.y, q.z};
    const V3 t = cross(u, v) * 2.0f;
    return v + t * q.w + cross(u, t);
}
// El giro más corto que lleva la dirección `a` a la `b`.
Quat arc(V3 a, V3 b) {
    a = normalized(a);
    b = normalized(b);
    const float d = dot(a, b);
    if (d < -0.9999f) return {0, 0, 1, 0};
    const V3 c = cross(a, b);
    const float s = std::sqrt((1.0f + d) * 2.0f);
    return {c.x / s, c.y / s, c.z / s, s * 0.5f};
}
// Ejes de Ratchet (delante, izquierda, arriba) a los del mundo: solo su giro en z.
V3 yaw_to_world(float yaw, V3 v) {
    const float c = std::cos(yaw), s = std::sin(yaw);
    return {v.x * c - v.y * s, v.x * s + v.y * c, v.z};
}
V3 world_to_yaw(float yaw, V3 v) { return yaw_to_world(-yaw, v); }

// ---------------------------------------------------------------------------------------------
// El esqueleto en reposo (moby_0.glb del jugador)
// ---------------------------------------------------------------------------------------------

V3 s_rest[k_joints];   // posición de cada hueso en el modelo (todos los giros de reposo son 0)
V3 s_local[k_joints];  // su traslación respecto a su padre
bool s_rest_ok = false;
int s_rest_level = -1000;

// Lee de un glb los nodos joint_NNN: su traslación y sus hijos, y suma el camino desde la raíz.
// Un lector a mano, justo para esto (el JSON del extractor: un objeto por nodo).
bool read_rest(int level) {
    std::string data;
    if (s_mod->game_data_dir("rac2", data) <= 0 || data.empty()) {
        log("sin carpeta de datos del juego");
        return false;
    }
    std::string bytes;
    std::string used;
    for (int l : {level, 1, 0}) {
        char name[16];
        std::snprintf(name, sizeof name, "level_%02d", l);
        used = data + "/port/" + s_version + "/" + name + "/mobys/moby_0.glb";
        std::ifstream file(used, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
        if (bytes.size() >= 20) break;
    }
    if (bytes.size() < 20) {
        log("no se pudo leer el modelo de Ratchet (moby_0.glb)");
        return false;
    }
    uint32_t json_length = 0;
    std::memcpy(&json_length, bytes.data() + 12, 4);
    const std::string json = bytes.substr(20, json_length);
    // La lista de nodos (la escena también tiene una "nodes", de números): la que empieza por '{'.
    size_t at = std::string::npos;
    for (size_t k = json.find("\"nodes\""); k != std::string::npos; k = json.find("\"nodes\"", k + 1)) {
        const size_t open = json.find('[', k);
        const size_t first = open == std::string::npos ? open : json.find_first_not_of(" \t\r\n", open + 1);
        if (first != std::string::npos && json[first] == '{') {
            at = open;
            break;
        }
    }
    if (at == std::string::npos) {
        log("el modelo de Ratchet no tiene lista de nodos");
        return false;
    }
    // Parte el arreglo de nodos en objetos (contando llaves fuera de las cadenas).
    std::vector<std::string> nodes;
    int depth = 0;
    bool in_string = false;
    size_t start = 0;
    for (size_t i = at + 1; i < json.size(); ++i) {
        const char c = json[i];
        if (in_string) {
            if (c == '\\') ++i;
            else if (c == '"') in_string = false;
            continue;
        }
        if (c == '"') in_string = true;
        else if (c == '{') {
            if (depth++ == 0) start = i;
        } else if (c == '}') {
            if (--depth == 0) nodes.push_back(json.substr(start, i - start + 1));
        } else if (c == ']' && depth == 0) {
            break;
        }
    }
    auto floats = [](const std::string& node, const char* key, std::vector<float>& out) {
        out.clear();
        const size_t k = node.find(key);
        if (k == std::string::npos) return;
        const size_t open = node.find('[', k), close = node.find(']', open);
        std::string list = node.substr(open + 1, close - open - 1);
        for (char& ch : list) {
            if (ch == ',') ch = ' ';
        }
        const char* p = list.c_str();
        char* end = nullptr;
        for (float v = std::strtof(p, &end); end != p; v = std::strtof(p, &end)) {
            out.push_back(v);
            p = end;
        }
    };
    std::vector<int> joint_of(nodes.size(), -1);
    for (size_t n = 0; n < nodes.size(); ++n) {
        int j = -1;
        const size_t k = nodes[n].find("\"joint_");
        if (k != std::string::npos && std::sscanf(nodes[n].c_str() + k, "\"joint_%d\"", &j) == 1 && j >= 0 &&
            j < k_joints) {
            joint_of[n] = j;
        }
    }
    std::vector<V3> local(k_joints);
    std::vector<int> parent(k_joints, -1);
    int found = 0;
    std::vector<float> v;
    for (size_t n = 0; n < nodes.size(); ++n) {
        const int j = joint_of[n];
        if (j < 0) continue;
        ++found;
        floats(nodes[n], "\"translation\"", v);
        if (v.size() == 3) local[j] = {v[0], v[1], v[2]};
        floats(nodes[n], "\"children\"", v);
        for (float c : v) {
            const size_t child = static_cast<size_t>(c);
            if (child < nodes.size() && joint_of[child] >= 0) parent[joint_of[child]] = j;
        }
    }
    for (int j = 0; j < k_joints; ++j) {
        s_local[j] = local[j];
        V3 p = local[j];
        for (int a = parent[j], guard = 0; a >= 0 && guard < k_joints; a = parent[a], ++guard) p = p + local[a];
        s_rest[j] = p;
    }
    log("reposo leído de %s: %d huesos; oreja izq. en (%.2f, %.2f, %.2f), cola en (%.2f, %.2f, %.2f)", used.c_str(),
        found, s_rest[41].x, s_rest[41].y, s_rest[41].z, s_rest[104].x, s_rest[104].y, s_rest[104].z);
    return found >= 111;
}

// ---------------------------------------------------------------------------------------------
// La pose animada, leída de la memoria del juego
//
// Como hace el port para dibujarlo (port/scene/moby_pose.cpp de OpenRAC, a su vez de ReRAC, para
// R&C1; en GC los campos del moby van 0x10 antes): el
// moby dice qué dos fotogramas de animación mezcla y cuánto; cada fotograma guarda un cuaternión
// por hueso (cuatro enteros de 16 bits / 32768, con x, y, z cambiados de signo) y la clase dice el
// padre de cada hueso. Para Ratchet en el juego bastan los giros (las traslaciones, las de reposo
// del glb: así va desde la 0.1.0); para el de las cinemáticas también cuentan las traslaciones
// animadas. Ni las escalas ni los modificadores del juego cuentan: es aproximado, pero la
// dirección de cada hueso es la que se ve.
// ---------------------------------------------------------------------------------------------

constexpr gaddr k_ram_mask = 0x01FFFFFFu;  // los 32 MB de la PS2
constexpr gaddr k_ram_size = 0x02000000u;
constexpr gaddr k_scratchpad = 0x70000000u;

struct AnimPose {
    Quat rot[k_joints];  // giro de cada hueso en el modelo
    V3 pos[k_joints];    // sitio de cada hueso en el modelo
};
AnimPose s_anim;
int s_parent[k_joints];    // el padre de cada hueso (-1 la raíz), de la clase
bool s_anim_live = false;  // false: la pose de reposo (no se pudo leer la animación)
uint32_t s_anim_fail_logged = 0;

bool ram_ok(gaddr a, uint32_t bytes) {
    a &= k_ram_mask;
    return a != 0 && a + bytes <= k_ram_size;
}
// Fuera de los 32 MB (un puntero roto del juego, por ejemplo) devuelve 0 en vez de leer más allá.
template <class T>
T ram(gaddr a) {
    a &= k_ram_mask;
    if (a + sizeof(T) > k_ram_size) return T{};
    return s_mod->memory().read<T>(a);
}

bool key_quat(gaddr key, int j, Quat& q) {
    const gaddr at = key + 0x10 + 8u * static_cast<uint32_t>(j);
    const int16_t x = ram<int16_t>(at), y = ram<int16_t>(at + 2), z = ram<int16_t>(at + 4), w = ram<int16_t>(at + 6);
    if (x == 0 && y == 0 && z == 0 && w == 0) return false;
    q = {x / 32768.0f, y / 32768.0f, z / 32768.0f, w / 32768.0f};
    return true;
}

bool key_ok(gaddr key, int joints) {
    if (!ram_ok(key, 0x10 + 8u * static_cast<uint32_t>(joints))) return false;
    const uint16_t quat_bytes = ram<uint16_t>(key + 8);
    return quat_bytes >= 8 * joints && quat_bytes <= 8 * 0x70;
}

// Las traslaciones que trae un fotograma (registros de 8 bytes tras los de escala: s16 x, y, z en
// 1/1024 de unidad del modelo, y el hueso): en las escenas el cuerpo entero se mueve así (la cadera,
// hueso 1, sube y baja al saltar de la nave). Sin registro, la de reposo.
void key_trans(gaddr key, V3* out, bool* has) {
    const uint16_t quat_bytes = ram<uint16_t>(key + 8), scale_count = ram<uint16_t>(key + 0xA),
                   offset = ram<uint16_t>(key + 0xC), count = ram<uint16_t>(key + 0xE);
    if (offset != quat_bytes + 8u * scale_count || count > k_joints || !ram_ok(key, 0x10u + offset + 8u * count)) return;
    for (uint32_t i = 0; i < count; ++i) {
        const gaddr r = key + 0x10 + offset + 8 * i;
        const int j = static_cast<int8_t>(ram<uint8_t>(r + 6));
        if (j < 0 || j >= k_joints) continue;
        out[j] = V3{static_cast<float>(ram<int16_t>(r)), static_cast<float>(ram<int16_t>(r + 2)),
                    static_cast<float>(ram<int16_t>(r + 4))} * (1.0f / 1024.0f);
        has[j] = true;
    }
}

V3 s_trans[k_joints];  // la traslación de cada hueso respecto a su padre en este tick

bool read_anim(gaddr moby, bool with_trans = false) {
    if (!ram_ok(moby, 0x100)) return false;
    const gaddr cls = ram<uint32_t>(moby + 0x24);
    if (!ram_ok(cls, 0x48)) return false;
    const int joints = ram<uint8_t>(cls + 0x08);
    const gaddr common = ram<uint32_t>(cls + 0x18);
    if (joints != k_joints || !ram_ok(common, 0x10u * joints)) return false;
    // GC guarda los dos fotogramas 0x10 antes que R&C1 (+0x58 y +0x5C; visto en la memoria del
    // juego: 888 bytes de giros = 8 x 111 huesos) y la mezcla, por lo mismo, en +0x44.
    gaddr key_a = ram<uint32_t>(moby + 0x58), key_b = ram<uint32_t>(moby + 0x5C);
    float t = ram<float>(moby + 0x44);
    bool have_a = key_ok(key_a, joints), have_b = key_ok(key_b, joints);
    if (!have_a && have_b) {
        key_a = key_b;
        have_a = true;
        have_b = false;
    }
    if (!have_a) return false;
    if (!have_b || !(t > 0.0f && t <= 1.0f)) t = 0.0f;
    for (int j = 0; j < k_joints; ++j) s_trans[j] = s_local[j];
    if (with_trans) {
        V3 ta[k_joints], tb[k_joints];
        bool ha[k_joints] = {}, hb[k_joints] = {};
        key_trans(key_a, ta, ha);
        if (t > 0.0f) key_trans(key_b, tb, hb);
        for (int j = 0; j < k_joints; ++j) {
            if (!ha[j] && !hb[j]) continue;
            const V3 a = ha[j] ? ta[j] : s_local[j], b = hb[j] ? tb[j] : s_local[j];
            s_trans[j] = t > 0.0f ? a + (b - a) * t : a;
        }
    }
    for (int j = 0; j < joints; ++j) {
        Quat qa{}, qb{};
        if (!key_quat(key_a, j, qa)) return false;
        if (t > 0.0f && key_quat(key_b, j, qb)) {
            // nlerp por el camino corto.
            const float d = qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w;
            const float sb = d < 0.0f ? -t : t;
            qa = {qa.x * (1 - t) + qb.x * sb, qa.y * (1 - t) + qb.y * sb, qa.z * (1 - t) + qb.z * sb,
                  qa.w * (1 - t) + qb.w * sb};
        }
        const float l = std::sqrt(qa.x * qa.x + qa.y * qa.y + qa.z * qa.z + qa.w * qa.w);
        if (!(l > 1e-4f)) return false;
        // El juego guarda el giro al revés (x, y, z con el signo cambiado).
        const Quat local{-qa.x / l, -qa.y / l, -qa.z / l, qa.w / l};
        const uint32_t word = ram<uint32_t>(common + 0x10u * j + 0xC);
        int parent = -1;
        if (word >= k_scratchpad && ((word - k_scratchpad) & 0x3F) == 0) parent = static_cast<int>((word - k_scratchpad) / 0x40);
        if (parent >= j) parent = -1;  // los padres van antes que los hijos
        s_parent[j] = parent;
        if (parent < 0) {
            s_anim.rot[j] = local;
            s_anim.pos[j] = s_trans[j];
        } else {
            s_anim.rot[j] = mul(s_anim.rot[parent], local);
            s_anim.pos[j] = s_anim.pos[parent] + rotate(s_anim.rot[parent], s_trans[j]);
        }
    }
    return true;
}

void use_rest_pose() {
    for (int j = 0; j < k_joints; ++j) {
        s_anim.rot[j] = Quat{};
        s_anim.pos[j] = s_rest[j];
    }
}

// ---------------------------------------------------------------------------------------------
// Las cadenas
// ---------------------------------------------------------------------------------------------

struct Settings {
    float stiffness;      // cuánto vuelve hacia su sitio cada tick el primer hueso, el de la base (0 a 1)
    float damping;        // cuánta velocidad pierde cada tick (0 a 1)
    float max_deg;        // giro máximo del hueso de la base respecto a su sitio (la punta, el 60 %)
    float tip_stiffness;  // la rigidez de la punta respecto a su padre: más que la base, para que la
                          // cadena entera se balancee desde la raíz en vez de latiguear solo la punta
    float inertia;        // cuánto exagera la inercia (1 = la de verdad)
    float wind = 1.0f;    // cuánto le empuja el aire (la cola, más pesada, menos)
};

struct Chain {
    const char* name;
    std::vector<int> joints;  // de la raíz a la punta
    Settings* settings;
    // Partículas: una por hueso más una punta de más (prolonga el último hueso), en el mundo.
    std::vector<V3> rest;  // sitio en el modelo según la animación de este tick
    std::vector<V3> pos, prev;
    std::vector<float> len;  // largo del hueso que llega a cada partícula (mundo)
    V3 last_carried{};        // lo que el cuerpo arrastró la raíz el tick anterior
    float max_angle_seen = 0;
    float angles[8] = {};  // giro del mod en cada hueso este tick (grados)
};

// 0.2.0: Christian quiere que la oreja se doble desde la base y que todo se mueva más (exagerado).
Settings s_ear{0.045f, 0.14f, 60.0f, 0.20f, 2.0f};
Settings s_tail{0.035f, 0.18f, 45.0f, 0.12f, 1.7f};
std::vector<Chain> make_chains() {
    return {
        {"oreja izq.", {41, 42, 43}, &s_ear},
        {"oreja der.", {44, 45, 46}, &s_ear},
        {"cola", {104, 105, 106, 107, 108, 109, 110}, &s_tail},
    };
}
std::vector<Chain> s_chains = make_chains();  // las de Ratchet en el juego

V3 s_push{};  // empujón de prueba, ejes de Ratchet
uint32_t s_push_from = 0, s_push_to = 0;

// Del modelo al mundo: mundo = posición + giro(modelo * escala). Ratchet en el juego solo gira en
// z (su yaw); el de las cinemáticas puede ir como sea.
struct Body {
    V3 position;
    Quat rot{};
    float scale = 1;
};
Quat yaw_quat(float yaw) { return {0, 0, std::sin(yaw * 0.5f), std::cos(yaw * 0.5f)}; }
Body s_last{};
bool s_started = false;

V3 to_world(const Body& b, V3 model) { return b.position + rotate(b.rot, model * b.scale); }
V3 to_model(const Body& b, V3 world) { return rotate(conj(b.rot), world - b.position) * (1.0f / b.scale); }

// El sitio de cada partícula en el modelo, con la pose animada de este tick. La punta de más va
// donde iría un hijo del último hueso, separado de él lo que él lo está de su padre.
void place_chain(Chain& c) {
    const size_t n = c.joints.size();
    c.rest.resize(n + 1);
    for (size_t i = 0; i < n; ++i) c.rest[i] = s_anim.pos[c.joints[i]];
    const int last = c.joints[n - 1];
    c.rest[n] = s_anim.pos[last] + rotate(s_anim.rot[last], s_local[last]);
}

void reset_chain(Chain& c, const Body& b) {
    const size_t n = c.joints.size();
    place_chain(c);
    c.pos.resize(n + 1);
    c.len.assign(n + 1, 0.0f);
    for (size_t i = 0; i <= n; ++i) {
        c.pos[i] = to_world(b, c.rest[i]);
        if (i > 0) c.len[i] = length(c.rest[i] - c.rest[i - 1]) * b.scale;
    }
    c.prev = c.pos;
    c.last_carried = {};
}

// Un tick de la cadena: devuelve los giros de sus huesos (en el marco de cada hueso).
void step_chain(Chain& c, const Body& b, V3 push_world, std::vector<openrac_joint_offset>& out) {
    const Settings& s = *c.settings;
    const size_t n = c.joints.size();
    place_chain(c);
    // La raíz va pegada a su hueso; lo que ella se mueve en el tick es el arrastre del cuerpo.
    const V3 root = to_world(b, c.rest[0]);
    const V3 carried = root - c.pos[0];
    c.pos[0] = c.prev[0] = root;
    // La inercia exagerada: el acelerón del cuerpo este tick, empujando hacia atrás de más.
    const V3 extra = (carried - c.last_carried) * -(s.inertia - 1.0f);
    c.last_carried = carried;
    for (size_t i = 1; i <= n; ++i) {
        // De la base (0) a la punta (1): la rigidez y el giro máximo de esta partícula.
        const float along = n > 1 ? static_cast<float>(i - 1) / static_cast<float>(n - 1) : 0.0f;
        const float stiffness = s.stiffness + (s.tip_stiffness - s.stiffness) * along;
        const float max_deg = s.max_deg * (1.0f - 0.4f * along);
        // Verlet: la velocidad que traía, más el empujón. La amortiguación solo frena lo que la
        // partícula se mueve respecto al cuerpo: correr no la frena (eso será el viento).
        const V3 own = c.pos[i] - c.prev[i];
        const V3 velocity = carried + (own - carried) * (1.0f - s.damping);
        c.prev[i] = c.pos[i];
        V3 p = c.pos[i] + velocity + extra + push_world * (k_dt * k_dt);
        // El muelle: hacia su sitio en la animación, colgado de la partícula anterior (como va ahora).
        const V3 bone = rotate(b.rot, (c.rest[i] - c.rest[i - 1]) * b.scale);
        const V3 target = c.pos[i - 1] + bone;
        p = p + (target - p) * stiffness;
        // Ni más ni menos largo que el hueso, ni más torcido que max_deg respecto a su sitio.
        V3 dir = normalized(p - c.pos[i - 1]);
        const V3 rest_dir = normalized(bone);
        const float angle = std::acos(std::clamp(dot(dir, rest_dir), -1.0f, 1.0f));
        const float limit = max_deg * k_deg;
        if (angle > limit) {
            const V3 axis = normalized(cross(rest_dir, dir));
            const Quat q{axis.x * std::sin(limit * 0.5f), axis.y * std::sin(limit * 0.5f),
                         axis.z * std::sin(limit * 0.5f), std::cos(limit * 0.5f)};
            dir = rotate(q, rest_dir);
        }
        c.pos[i] = c.pos[i - 1] + dir * c.len[i];
    }
    // De las partículas a giros: cada hueso apunta a la partícula siguiente. `acc` es lo que los
    // giros del mod en los huesos de antes de la cadena ya han girado este (en el modelo); el marco
    // del hueso es ese giro por el suyo de la animación, y el giro del mod va en ese marco.
    Quat acc{};
    float max_angle = 0;
    for (size_t i = 0; i < n; ++i) {
        const V3 anim_bone = c.rest[i + 1] - c.rest[i];
        const V3 now = rotate(acc, anim_bone);
        const V3 want = to_model(b, c.pos[i + 1]) - to_model(b, c.pos[i]);
        const Quat d = arc(now, want);
        const Quat frame = mul(acc, s_anim.rot[c.joints[i]]);
        const Quat local = mul(mul(conj(frame), d), frame);
        acc = mul(d, acc);
        const float a = 2.0f * std::acos(std::clamp(std::fabs(local.w), 0.0f, 1.0f)) / k_deg;
        if (i < 8) c.angles[i] = a;
        max_angle = std::max(max_angle, a);
        openrac_joint_offset o{};
        o.joint = static_cast<uint32_t>(c.joints[i]);
        // El juego guarda los cuaterniones con x, y, z cambiados de signo (visto en la fase 0).
        o.rotation[0] = -local.x;
        o.rotation[1] = -local.y;
        o.rotation[2] = -local.z;
        o.rotation[3] = local.w;
        out.push_back(o);
    }
    c.max_angle_seen = max_angle;
}

// ---------------------------------------------------------------------------------------------
// Sonda de cinemáticas (ET_SCENE=1): qué moby hace de Ratchet en las escenas del motor del juego
// ---------------------------------------------------------------------------------------------

int s_scene_probe = 0;
int s_last_phase = -1;
uint32_t s_scene_ticks = 0;

int class_joints(gaddr moby) {
    if (!ram_ok(moby, 0x100)) return -1;
    const gaddr cls = ram<uint32_t>(moby + 0x24);
    return ram_ok(cls, 0x48) ? ram<uint8_t>(cls + 0x08) : -1;
}

void scene_probe() {
    const openrac_play_status st = s_mod->play_status();
    if (st.phase != s_last_phase) {
        log("fase %d -> %d (3 jugando, 4 escena, 5 menú) en el tick %u, nivel %d", s_last_phase, st.phase, s_tick,
            st.level);
        s_last_phase = st.phase;
        s_scene_ticks = 0;
    }
    if (st.phase != OPENRAC_PLAY_SCENE) return;
    if (s_scene_ticks++ % 50 != 0) return;
    const gaddr hero_moby = ram<uint32_t>(s_hero + k_moby);
    const int hero_slot = hero_moby != 0 ? s_mod->moby_slot_of(hero_moby) : -1;
    const gaddr base = hero_slot >= 0 ? hero_moby - 0x100u * static_cast<uint32_t>(hero_slot) : 0;
    const std::vector<openrac_moby> list = s_mod->moby_list();
    log("escena, tick %u: %zu mobys; el héroe en el hueco %d (moby %08X)", s_scene_ticks - 1, list.size(), hero_slot,
        hero_moby);
    for (const openrac_moby& m : list) {
        const gaddr addr = base + 0x100u * static_cast<uint32_t>(m.slot);
        const int joints = base != 0 ? class_joints(addr) : -1;
        const bool actor = (m.flags & OPENRAC_MOBY_SCENE) != 0;
        if (!(actor || m.slot == hero_slot || joints >= 60)) continue;
        log("  hueco %d clase %d huesos %d%s%s%s%s pos (%.1f, %.1f, %.1f) giro %.2f escala %.3f anim %u/%u", m.slot,
            m.oclass, joints, actor ? " ACTOR" : "", m.slot == hero_slot ? " HÉROE" : "",
            (m.flags & OPENRAC_MOBY_DRAWN) ? " dibujado" : "", (m.flags & OPENRAC_MOBY_HIDDEN) ? " oculto" : "",
            m.position[0], m.position[1], m.position[2], m.rotation[2], m.scale, m.seq, m.frame);
    }
}

// ---------------------------------------------------------------------------------------------
// El viento (fase 2)
//
// Dos vientos que se suman y empujan cada partícula según el aire que le pasa por encima:
//  - el de correr: el aire está quieto y Ratchet se mueve, así que le da en la cara (y por debajo
//    al caer): aire relativo = viento - velocidad de Ratchet;
//  - el de la zona: el mapa partido en una cuadrícula invisible (casillas de ET_WIND_CELL
//    unidades); cada esquina tiene su viento al azar, pero siempre el mismo para ese sitio y ese
//    nivel (unas en calma, otras con ventolera), y entre esquinas cambia poco a poco. Encima,
//    ráfagas: la fuerza sube y baja y la dirección se mece, despacio.
// Además, la punta tiembla un poco con el aire (flutter), más cuanto más fuerte sopla.
// ---------------------------------------------------------------------------------------------

float s_wind_k = 8.0f;       // aceleración por unidad de aire relativo (1/s): corriendo (6 u/s), orejas atrás
float s_wind_max = 5.0f;     // viento de zona más fuerte (unidades/s; Ratchet corre a unas 6)
float s_wind_cell = 30.0f;   // lado de cada casilla (unidades)
float s_wind_scene = 0.5f;   // el viento de zona en las cinemáticas, a esta fracción
float s_flutter = 0.35f;     // temblor de la punta (fracción del empuje)
bool s_wind_run = true, s_wind_zone = true;
bool s_wind_test = false;    // ET_WIND_TEST=1: todas las esquinas a tope (para probar)

uint32_t hash3(int a, int b, int c) {
    uint32_t h = 0x9E3779B9u ^ static_cast<uint32_t>(a) * 0x85EBCA6Bu;
    h ^= static_cast<uint32_t>(b) * 0xC2B2AE35u + (h << 6) + (h >> 2);
    h ^= static_cast<uint32_t>(c) * 0x27D4EB2Fu + (h << 6) + (h >> 2);
    h ^= h >> 16;
    h *= 0x7FEB352Du;
    h ^= h >> 15;
    h *= 0x846CA68Bu;
    h ^= h >> 16;
    return h;
}
float unit(uint32_t h) { return static_cast<float>(h & 0xFFFFFFu) / static_cast<float>(0x1000000); }
float smooth(float t) { return t * t * (3.0f - 2.0f * t); }

// Ruido suave de una dimensión entre -1 y 1 (para las ráfagas).
float noise1(float x, int seed) {
    const float f = std::floor(x);
    const int i = static_cast<int>(f);
    const float a = unit(hash3(seed, i, 77)) * 2 - 1, b = unit(hash3(seed, i + 1, 77)) * 2 - 1;
    return a + (b - a) * smooth(x - f);
}

V3 zone_node(int level, int cx, int cy) {
    const uint32_t h = hash3(level * 7919 + 13, cx, cy);
    const float angle = unit(h) * 6.2831853f;
    // Un cuarto de las esquinas en calma; el resto, de brisa a ventolera.
    const float r = std::clamp((unit(hash3(cx, cy, level + 101)) - 0.25f) / 0.75f, 0.0f, 1.0f);
    const float strength = s_wind_test ? 1.0f : std::pow(r, 1.5f);
    return V3{std::cos(angle), std::sin(angle), 0} * strength;
}

V3 zone_wind(int level, V3 where, float time) {
    const float gx = where.x / s_wind_cell, gy = where.y / s_wind_cell;
    const float fx = std::floor(gx), fy = std::floor(gy);
    const int cx = static_cast<int>(fx), cy = static_cast<int>(fy);
    const float u = smooth(gx - fx), v = smooth(gy - fy);
    const V3 a = zone_node(level, cx, cy), b = zone_node(level, cx + 1, cy);
    const V3 c = zone_node(level, cx, cy + 1), d = zone_node(level, cx + 1, cy + 1);
    V3 w = (a * (1 - u) + b * u) * (1 - v) + (c * (1 - u) + d * u) * v;
    // Ráfagas: la fuerza entre el 35 % y el 100 %, la dirección meciéndose hasta unos 25°.
    const float gust = 0.675f + 0.325f * noise1(time * 0.45f, level + 3) + 0.15f * noise1(time * 1.7f, level + 5);
    const float sway = 0.45f * noise1(time * 0.2f, level + 9);
    const float cs = std::cos(sway), sn = std::sin(sway);
    w = V3{w.x * cs - w.y * sn, w.x * sn + w.y * cs, 0};
    return w * (s_wind_max * std::clamp(gust, 0.0f, 1.2f));
}

// El empuje del aire sobre las partículas de una cadena: proporcional al aire relativo, más un
// temblor que cambia rápido (distinto en cada cadena) y crece con el aire.
V3 wind_push(V3 air, const Chain& c, size_t index, float time) {
    V3 push = air * (s_wind_k * c.settings->wind);
    const float strength = length(push);
    if (strength > 1e-4f && s_flutter > 0) {
        const int seed = 31 + static_cast<int>(index) * 17;
        const V3 jitter{noise1(time * 7.0f, seed), noise1(time * 8.3f, seed + 1), noise1(time * 9.1f, seed + 2)};
        push = push + jitter * (strength * s_flutter);
    }
    return push;
}

V3 s_hero_vel{};           // velocidad de Ratchet (unidades/s), medida y suavizada
V3 s_hero_air{};           // el aire que le da este tick (para el registro)
V3 s_hero_zone{};

uint32_t s_bad_hero_logged = 0;
uint32_t s_bad_hero_ticks = 0;  // ticks seguidos sin un Ratchet válido (al cargar un nivel hay alguno)

void hero_tick() {
    const gaddr moby = ram<uint32_t>(s_hero + k_moby);
    // Un moby del nivel con el esqueleto de Ratchet; si no, no es él (otra versión del juego con el
    // héroe en otro sitio): el mod no toca nada.
    if (moby == 0 || s_mod->moby_slot_of(moby) < 0 || class_joints(moby) != k_joints) {
        if (++s_bad_hero_ticks == 100 && s_bad_hero_logged++ == 0) {
            log("no encuentro a Ratchet en %08X (moby %08X, %d huesos): el mod se queda quieto", s_hero, moby,
                class_joints(moby));
        }
        return;
    }
    s_bad_hero_ticks = 0;
    const bool live = read_anim(moby);
    if (!live) {
        use_rest_pose();
        if (s_anim_fail_logged++ < 3) {
            log("no se pudo leer la animación de Ratchet: uso la pose de reposo");
            if (std::getenv("ET_DUMP") != nullptr && ram_ok(moby, 0x100)) {
                for (uint32_t o = 0; o < 0x100; o += 0x20) {
                    log("  moby %08X +%02X: %08X %08X %08X %08X %08X %08X %08X %08X", moby, o, ram<uint32_t>(moby + o),
                        ram<uint32_t>(moby + o + 4), ram<uint32_t>(moby + o + 8), ram<uint32_t>(moby + o + 12),
                        ram<uint32_t>(moby + o + 16), ram<uint32_t>(moby + o + 20), ram<uint32_t>(moby + o + 24),
                        ram<uint32_t>(moby + o + 28));
                }
                const gaddr cls = ram<uint32_t>(moby + 0x24);
                if (ram_ok(cls, 0x48)) {
                    for (uint32_t o = 0; o < 0x40; o += 0x20) {
                        log("  clase %08X +%02X: %08X %08X %08X %08X %08X %08X %08X %08X", cls, o, ram<uint32_t>(cls + o),
                            ram<uint32_t>(cls + o + 4), ram<uint32_t>(cls + o + 8), ram<uint32_t>(cls + o + 12),
                            ram<uint32_t>(cls + o + 16), ram<uint32_t>(cls + o + 20), ram<uint32_t>(cls + o + 24),
                            ram<uint32_t>(cls + o + 28));
                    }
                }
            }
        }
    } else if (!s_anim_live) {
        log("animación de Ratchet leída de la memoria: pelvis (%.2f, %.2f, %.2f), tobillos z %.2f / %.2f, punta de la cola (%.2f, %.2f, %.2f)",
            s_anim.pos[1].x, s_anim.pos[1].y, s_anim.pos[1].z, s_anim.pos[94].z, s_anim.pos[100].z, s_anim.pos[110].x,
            s_anim.pos[110].y, s_anim.pos[110].z);
    }
    s_anim_live = live;
    openrac_pose pose{};
    pose.size = sizeof pose;
    if (!s_mod->hero_pose(pose)) {
        s_started = false;
        return;
    }
    Body b;
    b.position = {pose.position[0], pose.position[1], pose.position[2]};
    b.rot = yaw_quat(pose.rotation[2]);
    b.scale = pose.scale > 0.0f ? pose.scale : 1.0f;
    // Sin empezar, o un salto de sitio (teletransporte, reaparecer): todo a su sitio.
    if (!s_started || length(b.position - s_last.position) > 3.0f) {
        for (Chain& c : s_chains) reset_chain(c, b);
        s_started = true;
        s_hero_vel = {};
        s_last = b;  // sin velocidad de más al aparecer
        log("cadenas a su sitio (escala %.3f)", b.scale);
    }
    const bool pushing = s_tick >= s_push_from && s_tick < s_push_to;
    const V3 push_world = pushing ? rotate(b.rot, s_push) : V3{};
    // El aire: su velocidad (de un tick a otro, suavizada para que un tirón no sea un vendaval).
    const float time = static_cast<float>(s_tick) * k_dt;
    const V3 measured = (b.position - s_last.position) * (1.0f / k_dt);
    s_hero_vel = s_hero_vel + (measured - s_hero_vel) * 0.35f;
    s_hero_zone = s_wind_zone ? zone_wind(s_rest_level, b.position, time) : V3{};
    s_hero_air = s_hero_zone - (s_wind_run ? s_hero_vel : V3{});
    std::vector<openrac_joint_offset> offsets;
    for (size_t k = 0; k < s_chains.size(); ++k) {
        step_chain(s_chains[k], b, push_world + wind_push(s_hero_air, s_chains[k], k, time), offsets);
    }
    if (!s_off) s_mod->hero_set_joints(offsets);
    if (s_verbose && s_verbose >= 2 && s_tick % 5 == 0) {
        const Chain& c = s_chains[2];
        char text[400];
        int w = std::snprintf(text, sizeof text, "cola t=%u heroe (%.4f %.4f %.4f) yaw %.4f esc %.4f:", s_tick, b.position.x,
                              b.position.y, b.position.z, pose.rotation[2], b.scale);
        for (size_t i = 1; i < c.pos.size() && w < 380; ++i) {
            const V3 m = to_model(b, c.pos[i]) - c.rest[i];
            w += std::snprintf(text + w, sizeof text - w, " %.2f/%.2f/%.2f", m.x, m.y, m.z);
        }
        log("%s", text);
    }
    if (s_verbose && s_tick % 5 == 0) {
        log("t=%u huesos: oreja izq. %.0f/%.0f/%.0f, oreja der. %.0f/%.0f/%.0f, cola %.0f/%.0f/%.0f/%.0f/%.0f/%.0f/%.0f",
            s_tick, s_chains[0].angles[0], s_chains[0].angles[1], s_chains[0].angles[2], s_chains[1].angles[0],
            s_chains[1].angles[1], s_chains[1].angles[2], s_chains[2].angles[0], s_chains[2].angles[1],
            s_chains[2].angles[2], s_chains[2].angles[3], s_chains[2].angles[4], s_chains[2].angles[5],
            s_chains[2].angles[6]);
    }
    if (s_verbose && s_tick % 5 == 0) {
        const V3 run = world_to_yaw(pose.rotation[2], s_hero_vel), air = world_to_yaw(pose.rotation[2], s_hero_air);
        log("t=%u viento: velocidad %.2f u/s (del %.2f izq %.2f arr %.2f), zona %.2f u/s, aire en sus ejes (del %.2f izq %.2f arr %.2f)",
            s_tick, length(s_hero_vel), run.x, run.y, run.z, length(s_hero_zone), air.x, air.y, air.z);
        // Dónde va la punta de cada cadena respecto a la animación, en sus ejes (unidades del modelo).
        char tips[200];
        int w = 0;
        for (const Chain& c : s_chains) {
            const V3 d = to_model(b, c.pos.back()) - c.rest.back();
            w += std::snprintf(tips + w, sizeof tips - w, " %s %.2f/%.2f/%.2f", c.name, d.x, d.y, d.z);
        }
        log("t=%u puntas (del/izq/arr):%s", s_tick, tips);
    }
    if (s_verbose && s_tick % 5 == 0) {
        const V3 v = world_to_yaw(pose.rotation[2], {pose.velocity[0], pose.velocity[1], pose.velocity[2]});
        log("t=%u estado 0x%X vel (del %.2f izq %.2f arr %.2f) giro %.2f%s | grados: %s %.0f, %s %.0f, %s %.0f", s_tick,
            pose.state, v.x, v.y, v.z, pose.rotation[2], pushing && length(s_push) > 0 ? " EMPUJE" : "", s_chains[0].name, s_chains[0].max_angle_seen,
            s_chains[1].name, s_chains[1].max_angle_seen, s_chains[2].name, s_chains[2].max_angle_seen);
    }
    s_last = b;
}

// ---------------------------------------------------------------------------------------------
// Las cinemáticas del motor del juego
//
// En una escena (fase OPENRAC_PLAY_SCENE) el juego esconde a Ratchet y dibuja otro moby de su misma
// clase (0) y esqueleto (111 huesos) que hace la escena: el mod le pone las mismas físicas con
// moby_set_joints. Los vídeos no tienen moby, así que ahí no hay nada que mover.
//
// Su cuerpo es el del moby (sitio, giro en z y escala), pero en las escenas buena parte del
// movimiento va dentro de la animación (la cadera sube y baja al saltar de la nave): para él el mod
// lee también las traslaciones de los fotogramas, así la inercia nota esos saltos.
// ---------------------------------------------------------------------------------------------

struct SceneActor {
    int slot = -1;
    gaddr addr = 0;
    std::vector<Chain> chains = make_chains();
    Body last{};
    bool started = false;
    uint32_t ticks = 0;
    uint32_t fails = 0;
};
SceneActor s_scene;

// Sonda (ET_TRANS=1): qué llevan los dos fotogramas del moby además de los giros.
void dump_keys(gaddr moby, int slot) {
    float jp[3] = {};
    const bool jp_ok = s_mod->moby_joint_position(slot, 1, jp);
    log("claves t=%u: moby pos (%.2f, %.2f, %.2f) giro %08X %08X %08X esc %.3f t %.2f | joint_position(1) %s (%.2f, %.2f, %.2f)",
        s_scene.ticks, ram<float>(moby + 0x10), ram<float>(moby + 0x14), ram<float>(moby + 0x18), ram<uint32_t>(moby + 0xF0),
        ram<uint32_t>(moby + 0xF4), ram<uint32_t>(moby + 0xF8), ram<float>(moby + 0x2C), ram<float>(moby + 0x44),
        jp_ok ? "sí" : "no", jp[0], jp[1], jp[2]);
    for (int w = 0; w < 2; ++w) {
        const gaddr key = ram<uint32_t>(moby + (w ? 0x5C : 0x58));
        if (!ram_ok(key, 0x10)) continue;
        const uint16_t qwc = ram<uint16_t>(key + 6), qb = ram<uint16_t>(key + 8), sc = ram<uint16_t>(key + 0xA),
                       to = ram<uint16_t>(key + 0xC), tc = ram<uint16_t>(key + 0xE);
        char text[480];
        int n = std::snprintf(text, sizeof text, "  clave %c %08X: rate %.3f time %d qwc %u quats %u escalas %u tras@%u x%u:",
                              w ? 'B' : 'A', key, ram<float>(key), ram<int16_t>(key + 4), qwc, qb, sc, to, tc);
        const gaddr scale_at = key + 0x10 + qb;
        for (uint32_t i = 0; i < sc && i < 6 && n < 300; ++i) {
            const gaddr r = scale_at + 8 * i;
            n += std::snprintf(text + n, sizeof text - n, " E%u[%.2f %.2f %.2f]", ram<uint8_t>(r + 6),
                               ram<uint16_t>(r) / 4096.0f, ram<uint16_t>(r + 2) / 4096.0f, ram<uint16_t>(r + 4) / 4096.0f);
        }
        for (uint32_t i = 0; i < tc && i < 8 && n < 440; ++i) {
            const gaddr r = key + 0x10 + to + 8 * i;
            n += std::snprintf(text + n, sizeof text - n, " T%u[%d %d %d]", ram<uint8_t>(r + 6), ram<int16_t>(r),
                               ram<int16_t>(r + 2), ram<int16_t>(r + 4));
        }
        log("%s", text);
    }
}

void scene_release(const char* why) {
    if (s_scene.slot >= 0) {
        s_mod->moby_set_joints(s_scene.slot, {});
        log("escena: suelto el Ratchet del hueco %d (%s) tras %u ticks", s_scene.slot, why, s_scene.ticks);
    }
    s_scene = SceneActor{};
}

// El Ratchet de la escena: de la clase 0, con su esqueleto, dibujado y que no es el del jugador.
int find_scene_ratchet(gaddr& addr, openrac_moby& found) {
    const gaddr hero_moby = ram<uint32_t>(s_hero + k_moby);
    const int hero_slot = hero_moby != 0 ? s_mod->moby_slot_of(hero_moby) : -1;
    if (hero_slot < 0) return -1;
    const gaddr base = hero_moby - 0x100u * static_cast<uint32_t>(hero_slot);
    for (const openrac_moby& m : s_mod->moby_list()) {
        if (m.oclass != 0 || m.slot == hero_slot) continue;
        if ((m.flags & OPENRAC_MOBY_DRAWN) == 0 || (m.flags & OPENRAC_MOBY_HIDDEN) != 0) continue;
        const gaddr a = base + 0x100u * static_cast<uint32_t>(m.slot);
        if (class_joints(a) != k_joints) continue;
        addr = a;
        found = m;
        return m.slot;
    }
    return -1;
}

void scene_tick() {
    const openrac_play_status st = s_mod->play_status();
    gaddr addr = 0;
    openrac_moby m{};
    const int slot = st.phase == OPENRAC_PLAY_SCENE ? find_scene_ratchet(addr, m) : -1;
    if (slot != s_scene.slot) {
        scene_release(slot < 0 ? "fin de la escena" : "otro Ratchet");
        if (slot < 0) return;
        s_scene.slot = slot;
        s_scene.addr = addr;
        log("escena: Ratchet de la escena en el hueco %d (moby %08X), giro (%.2f, %.2f, %.2f) escala %.3f", slot, addr,
            m.rotation[0], m.rotation[1], m.rotation[2], m.scale);
    }
    if (slot < 0) return;
    ++s_scene.ticks;
    if (std::getenv("ET_TRANS") != nullptr && s_scene.ticks % 10 == 1) dump_keys(addr, slot);
    if (!read_anim(addr, true)) {
        if (s_scene.fails++ < 3) log("escena: no se pudo leer la animación del hueco %d", slot);
        s_mod->moby_set_joints(slot, {});
        s_scene.started = false;
        return;
    }
    // Su cuerpo: el del moby (en las escenas solo gira en z), y lo demás ya va en la animación.
    Body b;
    b.position = {m.position[0], m.position[1], m.position[2]};
    b.rot = yaw_quat(m.rotation[2]);
    b.scale = m.scale > 0.0f ? m.scale : 0.145f;
    // Al empezar, o un corte de plano que lo cambia de sitio: las cadenas a su sitio.
    if (!s_scene.started || length(b.position - s_scene.last.position) > 3.0f) {
        for (Chain& c : s_scene.chains) reset_chain(c, b);
        if (s_scene.started) log("escena: Ratchet salta de sitio (corte de plano), cadenas a su sitio");
        s_scene.started = true;
    }
    std::vector<openrac_joint_offset> offsets;
    const float time = static_cast<float>(s_tick) * k_dt;
    const V3 air = s_wind_zone ? zone_wind(s_rest_level, b.position, time) * s_wind_scene : V3{};
    for (size_t k = 0; k < s_scene.chains.size(); ++k) {
        step_chain(s_scene.chains[k], b, wind_push(air, s_scene.chains[k], k + 3, time), offsets);
    }
    s_scene.last = b;
    if (!s_off && !s_mod->moby_set_joints(slot, offsets) && s_scene.fails++ < 3) {
        log("escena: el port no aceptó los giros del hueco %d", slot);
    }
    if (s_verbose && s_scene.ticks % 5 == 0) {
        const V3 hip = to_world(b, s_anim.pos[1]);
        log("escena t=%u cadera (%.2f, %.2f, %.2f) | grados: oreja izq. %.0f/%.0f/%.0f, oreja der. %.0f/%.0f/%.0f, cola "
            "%.0f/%.0f/%.0f/%.0f/%.0f/%.0f/%.0f",
            s_scene.ticks, hip.x, hip.y, hip.z, s_scene.chains[0].angles[0], s_scene.chains[0].angles[1],
            s_scene.chains[0].angles[2], s_scene.chains[1].angles[0], s_scene.chains[1].angles[1],
            s_scene.chains[1].angles[2], s_scene.chains[2].angles[0], s_scene.chains[2].angles[1],
            s_scene.chains[2].angles[2], s_scene.chains[2].angles[3], s_scene.chains[2].angles[4],
            s_scene.chains[2].angles[5], s_scene.chains[2].angles[6]);
    }
}

void on_frame() {
    ++s_tick;
    if (s_scene_probe && s_mod->loaded_level() >= 0) scene_probe();
    const int level = s_mod->loaded_level();
    if (level < 0) {
        s_started = false;
        s_scene = SceneActor{};  // los giros por moby se van con el nivel
        return;
    }
    if (level != s_rest_level) {
        s_rest_level = level;
        s_rest_ok = read_rest(level);
        s_started = false;
        s_scene = SceneActor{};
    }
    if (!s_rest_ok) return;
    hero_tick();
    if (s_scenes) scene_tick();
}

void load(openrac::Mod& mod) {
    if (mod.game() != "rac2") throw openrac::Error("este mod es para Ratchet & Clank 2: Going Commando");
    s_version = mod.version();
    if (s_version == "pal") {
        s_hero = 0x00189EA0u;
    } else if (s_version == "ntsc" || s_version == "ntsc2") {
        s_hero = 0x00189E20u;
    } else {
        throw openrac::Error("este disco aún no está soportado (solo PAL y NTSC-U)");
    }
    if (const char* p = std::getenv("ET_HERO"); p != nullptr && *p) s_hero = static_cast<gaddr>(std::strtoul(p, nullptr, 16));
    if (mod.api().api_minor < 35) throw openrac::Error("hace falta OpenRAC con la API 1.35 o más nueva");
    s_mod = &mod;
    s_ear = {env_float("ET_EAR_STIFF", s_ear.stiffness), env_float("ET_EAR_DAMP", s_ear.damping),
             env_float("ET_EAR_MAX", s_ear.max_deg), env_float("ET_EAR_TIP", s_ear.tip_stiffness),
             env_float("ET_EAR_GAIN", s_ear.inertia)};
    s_tail = {env_float("ET_TAIL_STIFF", s_tail.stiffness), env_float("ET_TAIL_DAMP", s_tail.damping),
              env_float("ET_TAIL_MAX", s_tail.max_deg), env_float("ET_TAIL_TIP", s_tail.tip_stiffness),
              env_float("ET_TAIL_GAIN", s_tail.inertia)};
    s_ear.wind = env_float("ET_EAR_WIND", 1.0f);
    s_tail.wind = env_float("ET_TAIL_WIND", 0.7f);
    s_wind_k = env_float("ET_WIND_K", s_wind_k);
    s_wind_max = env_float("ET_WIND_MAX", s_wind_max);
    s_wind_cell = std::max(1.0f, env_float("ET_WIND_CELL", s_wind_cell));
    s_wind_scene = env_float("ET_WIND_SCENE", s_wind_scene);
    s_flutter = env_float("ET_FLUTTER", s_flutter);
    s_wind_run = env_float("ET_WIND_RUN", 1) != 0;
    s_wind_zone = env_float("ET_WIND_ZONE", 1) != 0;
    s_wind_test = env_float("ET_WIND_TEST", 0) != 0;
    if (env_float("ET_WIND", 1) == 0) s_wind_run = s_wind_zone = false;
    if (const char* p = std::getenv("ET_PUSH"); p != nullptr && *p) {
        std::sscanf(p, "%f,%f,%f", &s_push.x, &s_push.y, &s_push.z);
    }
    s_push_from = static_cast<uint32_t>(env_float("ET_PUSH_FROM", 0));
    s_push_to = static_cast<uint32_t>(env_float("ET_PUSH_TO", 1e9f));
    s_verbose = static_cast<int>(env_float("ET_LOG", 0));
    s_off = env_float("ET_OFF", 0) != 0;
    s_scene_probe = static_cast<int>(env_float("ET_SCENE", 0));
    s_scenes = env_float("ET_NO_SCENES", 0) == 0;
    mod.on_frame([] { on_frame(); });
    log("disco %s: el héroe en %08X", s_version.c_str(), s_hero);
    log("listo: orejas rigidez %.3f (punta %.2f) amort. %.2f máx %.0f° inercia x%.1f; cola %.3f (%.2f) %.2f %.0f° x%.1f",
        s_ear.stiffness, s_ear.tip_stiffness, s_ear.damping, s_ear.max_deg, s_ear.inertia, s_tail.stiffness,
        s_tail.tip_stiffness, s_tail.damping, s_tail.max_deg, s_tail.inertia);
    log("viento: correr %s, zonas %s (casillas de %.0f, hasta %.1f u/s; en escenas x%.2f), empuje %.2f (orejas x%.2f, cola "
        "x%.2f), temblor %.2f",
        s_wind_run ? "sí" : "no", s_wind_zone ? "sí" : "no", s_wind_cell, s_wind_max, s_wind_scene, s_wind_k, s_ear.wind,
        s_tail.wind, s_flutter);
}

}  // namespace

OPENRAC_MOD_CPP("rac2-ear-tail", "1.1.0", load)
