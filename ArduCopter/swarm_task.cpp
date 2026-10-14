#include "Copter.h"
#include "swarm_task.h"

#if MODE_FOLLOW_ENABLED && AP_FOLLOW_ENABLED && AP_SWARMMESH_ENABLED && AP_SWARMMESH_COORD_ENABLED

#include <AP_Follow/AP_Follow.h>
#include <AP_SwarmMesh/AP_SwarmMesh.h>
#include <cstring>

namespace {

constexpr uint8_t ROLE_AIR = 0;
constexpr uint8_t ROLE_GROUND = 1;
constexpr uint8_t ROLE_OUT = 2;
constexpr uint32_t LIFE_MS = 3000;
constexpr uint32_t SEQ_MS = 250;

struct Air {
    uint8_t sysid;
    int32_t lat;
    int32_t lng;
    int16_t rel_alt_m;
    int16_t vn;
    int16_t ve;
    int16_t vd;
    bool vel;
};

struct Picture {
    bool ground;
    uint8_t seq;
    int32_t glat;
    int32_t glng;
    Air air[2];
    uint8_t nair;
};

uint8_t s_user[32];
uint8_t s_user_len;
bool s_published;
uint8_t s_seq;
uint32_t s_seq_ms;
uint8_t s_seen_seq;
uint32_t s_seen_ms;
bool s_seen;

void put_i32(uint8_t *p, int32_t v)
{
    memcpy(p, &v, 4);
}

int32_t get_i32(const uint8_t *p)
{
    int32_t v;
    memcpy(&v, p, 4);
    return v;
}

float horiz_m(int32_t lat, int32_t lng, int32_t olat, int32_t olng)
{
    const Location a {lat, lng, 0, Location::AltFrame::ABOVE_ORIGIN};
    const Location b {olat, olng, 0, Location::AltFrame::ABOVE_ORIGIN};
    return a.get_distance(b);
}

bool ned_of(int32_t lat, int32_t lng, float alt_m, Vector3f &dist)
{
    const Location loc {lat, lng, int32_t(alt_m * 100.0f), Location::AltFrame::ABOVE_HOME};
    Vector3p neu;
    if (!loc.get_vector_from_origin_NEU_m(neu)) {
        return false;
    }
    Vector3p curr;
    if (!AP::ahrs().get_relative_position_NED_origin(curr)) {
        return false;
    }
    Vector3p tgt;
    tgt.xy() = neu.xy();
    tgt.z = -neu.z;
    dist = (tgt - curr).tofloat();
    return true;
}

uint8_t load_local_air(Air *air)
{
    uint8_t n = 0;
    AP_Follow &follow = AP::follow();
    for (uint8_t i = 0; i < AP_Follow::FOREIGN_MAX && n < 2; i++) {
        AP_Follow::ForeignFix fix;
        if (!follow.get_foreign_fix(i, fix) || fix.sysid < 100) {
            continue;
        }
        air[n].sysid = fix.sysid;
        air[n].lat = fix.lat;
        air[n].lng = fix.lng;
        air[n].rel_alt_m = fix.rel_alt_m;
        air[n].vn = fix.vn_cms;
        air[n].ve = fix.ve_cms;
        air[n].vd = fix.vd_cms;
        air[n].vel = true;
        n++;
    }
    return n;
}

void unpack_air(const uint8_t *u, uint8_t len, Air *air, uint8_t &nair)
{
    nair = 0;
    if (len < 11) {
        return;
    }
    uint8_t n = MIN(u[10], (uint8_t)2);
    for (uint8_t i = 0; i < n; i++) {
        const uint8_t *p = &u[11 + i * 10];
        if (uint16_t(11 + (i + 1) * 10) > len || p[0] < 100) {
            continue;
        }
        air[nair].sysid = p[0];
        air[nair].lat = get_i32(&p[1]);
        air[nair].lng = get_i32(&p[5]);
        air[nair].rel_alt_m = p[9];
        air[nair].vel = false;
        nair++;
    }
}

void bump_seq(uint32_t now)
{
    if (s_seq_ms == 0 || now - s_seq_ms >= SEQ_MS) {
        s_seq++;
        if (s_seq == 0) {
            s_seq = 1;
        }
        s_seq_ms = now;
    }
}

void fill_picture(AP_SwarmMesh *mesh, Picture &pic)
{
    memset(&pic, 0, sizeof(pic));
    const uint8_t nlocal = load_local_air(pic.air);
    pic.nair = nlocal;
    const uint32_t now = AP_HAL::millis();
    int32_t glat = 0;
    int32_t glng = 0;
    const bool ground = mesh->ground_designation(glat, glng, LIFE_MS);
    // Gateway holds the live fixes. Everyone else copies the basket, ground bit or not.
    if (nlocal > 0 || ground) {
        bump_seq(now);
        pic.ground = ground;
        pic.seq = s_seq;
        pic.glat = glat;
        pic.glng = glng;
        return;
    }

    bool found = false;
    uint8_t best_seq = 0;
    int32_t lat = 0;
    int32_t lng = 0;
    bool gbit = false;
    Air echoed[2] {};
    uint8_t n_echo = 0;
    const uint8_t n = mesh->count();
    for (uint8_t i = 0; i < n; i++) {
        AP_SwarmMesh::PeerState ps;
        if (!mesh->get_peer_data(i, ps)) {
            continue;
        }
        SwarmCoordState st;
        if (!mesh->get_peer_coord_state(st, ps.sysid) || st.user_len < 11 || st.user[1] == 0) {
            continue;
        }
        const uint8_t seq = st.user[1];
        if (found && (int8_t)(seq - best_seq) <= 0) {
            continue;
        }
        found = true;
        best_seq = seq;
        gbit = (st.user[0] & 1) != 0;
        lat = get_i32(&st.user[2]);
        lng = get_i32(&st.user[6]);
        unpack_air(st.user, st.user_len, echoed, n_echo);
    }
    if (!found) {
        return;
    }
    if (!s_seen || best_seq != s_seen_seq) {
        s_seen = true;
        s_seen_seq = best_seq;
        s_seen_ms = now;
    }
    if (now - s_seen_ms > LIFE_MS) {
        return;
    }
    pic.ground = gbit && lat != 0;
    pic.seq = best_seq;
    pic.glat = lat;
    pic.glng = lng;
    pic.nair = n_echo;
    for (uint8_t i = 0; i < n_echo; i++) {
        pic.air[i] = echoed[i];
    }
}

bool candidate(const AP_SwarmMesh::PeerState &ps)
{
    const uint32_t pos_bit = 1U << (uint8_t)AP_SwarmMesh::MsgFresh::GLOBAL_POSITION_INT;
    const uint32_t hb_bit = 1U << (uint8_t)AP_SwarmMesh::MsgFresh::HEARTBEAT;
    const uint32_t coord_bit = 1U << (uint8_t)AP_SwarmMesh::MsgFresh::COORDINATION;
    if (ps.sysid == 0 || ps.sysid >= 100 || ps.global_pos.x == 0) {
        return false;
    }
    if (!(ps.freshness & pos_bit) || !(ps.freshness & coord_bit) || ps.role == ROLE_OUT) {
        return false;
    }
    if ((ps.freshness & hb_bit) && !ps.armed_state) {
        return false;
    }
    return true;
}

bool here_ll(int32_t &lat, int32_t &lng)
{
    Location here;
    if (!AP::ahrs().get_location(here)) {
        return false;
    }
    lat = here.lat;
    lng = here.lng;
    return true;
}

uint8_t elect(AP_SwarmMesh *mesh, int32_t glat, int32_t glng, int32_t mylat, int32_t mylng)
{
    const uint8_t me = mavlink_system.sysid;
    uint8_t winner = me;
    float best = horiz_m(mylat, mylng, glat, glng);
    const uint8_t n = mesh->count();
    for (uint8_t i = 0; i < n; i++) {
        AP_SwarmMesh::PeerState ps;
        if (!mesh->get_peer_data(i, ps) || !candidate(ps)) {
            continue;
        }
        const float d = horiz_m(ps.global_pos.x, ps.global_pos.y, glat, glng);
        if (d < best - 0.5f || (fabsf(d - best) <= 0.5f && ps.sysid < winner)) {
            best = d;
            winner = ps.sysid;
        }
    }
    return winner;
}

int closest_air(const Picture &pic, int32_t lat, int32_t lng)
{
    int best = -1;
    float best_d = 0;
    for (uint8_t i = 0; i < pic.nair; i++) {
        const float d = horiz_m(lat, lng, pic.air[i].lat, pic.air[i].lng);
        if (best < 0 || d < best_d - 0.5f || (fabsf(d - best_d) <= 0.5f && pic.air[i].sysid < pic.air[best].sysid)) {
            best = int(i);
            best_d = d;
        }
    }
    return best;
}

void publish(AP_SwarmMesh *mesh, uint8_t role, int32_t lat, int32_t lng, const uint8_t *user)
{
    SwarmCoordState st {};
    st.role = role;
    st.target_lat = lat;
    st.target_lng = lng;
    st.user_len = 32;
    memcpy(st.user, user, 32);
    memcpy(s_user, user, 32);
    s_user_len = 32;
    s_published = true;
    mesh->set_coord_state(st);
}

void pack_user(uint8_t *u, const Picture &pic)
{
    memset(u, 0, 32);
    u[0] = pic.ground ? 1 : 0;
    u[1] = pic.seq;
    put_i32(&u[2], pic.glat);
    put_i32(&u[6], pic.glng);
    const uint8_t nair = MIN(pic.nair, (uint8_t)2);
    u[10] = nair;
    for (uint8_t i = 0; i < nair; i++) {
        uint8_t *p = &u[11 + i * 10];
        p[0] = pic.air[i].sysid;
        put_i32(&p[1], pic.air[i].lat);
        put_i32(&p[5], pic.air[i].lng);
        p[9] = (uint8_t)constrain_int16(pic.air[i].rel_alt_m, 0, 255);
    }
}

}  // namespace

bool swarm_task_pursuit_ned(Vector3f &dist_ned, Vector3f &vel_ned)
{
    AP_SwarmMesh *mesh = AP::swarmmesh();
    if (mesh == nullptr) {
        return false;
    }
    Picture pic;
    fill_picture(mesh, pic);
    vel_ned.zero();
    const uint8_t me = mavlink_system.sysid;
    uint8_t role = ROLE_AIR;
    int32_t tlat = 0;
    int32_t tlng = 0;
    int32_t mylat = 0;
    int32_t mylng = 0;
    bool have = false;
    const bool have_here = here_ll(mylat, mylng);
    if (pic.ground && have_here && elect(mesh, pic.glat, pic.glng, mylat, mylng) == me) {
        role = ROLE_GROUND;
        tlat = pic.glat;
        tlng = pic.glng;
        have = ned_of(pic.glat, pic.glng, 0.0f, dist_ned);
    } else if (pic.nair > 0 && have_here) {
        const int idx = closest_air(pic, mylat, mylng);
        if (idx >= 0) {
            const Air &air = pic.air[idx];
            tlat = air.lat;
            tlng = air.lng;
            have = ned_of(air.lat, air.lng, air.rel_alt_m, dist_ned);
            if (air.vel) {
                vel_ned = Vector3f(air.vn, air.ve, air.vd) * 0.01f;
            }
        }
    }
    uint8_t user[32];
    pack_user(user, pic);
    publish(mesh, role, tlat, tlng, user);
    return have;
}

void swarm_task_set_inactive()
{
    AP_SwarmMesh *mesh = AP::swarmmesh();
    if (mesh == nullptr) {
        return;
    }
    // Keep flooding the basket with role OUT so a disarmed gateway is not re-elected
    // and the next closest FOLLOW node still sees the targets.
    Picture pic;
    fill_picture(mesh, pic);
    if (pic.ground || pic.nair > 0) {
        uint8_t user[32];
        pack_user(user, pic);
        const int32_t lat = pic.ground ? pic.glat : pic.air[0].lat;
        const int32_t lng = pic.ground ? pic.glng : pic.air[0].lng;
        publish(mesh, ROLE_OUT, lat, lng, user);
        return;
    }
    if (!s_published) {
        return;
    }
    SwarmCoordState st {};
    st.role = ROLE_OUT;
    st.user_len = s_user_len;
    memcpy(st.user, s_user, s_user_len);
    mesh->set_coord_state(st);
}

#else

bool swarm_task_pursuit_ned(Vector3f &dist_ned, Vector3f &vel_ned)
{
    (void)dist_ned;
    (void)vel_ned;
    return false;
}

void swarm_task_set_inactive()
{
}

#endif
