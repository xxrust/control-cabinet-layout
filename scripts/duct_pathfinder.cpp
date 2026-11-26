// Generic 3D PathFinder (Negotiated Congestion) + Exact-Capsule Legalizer for Control Cabinet Ducts.
// Matches capsule_check.py and inline_fitting.py geometry semantics 1:1.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <random>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

static constexpr double INF = 1e30;

struct Vec3 {
    double x = 0, y = 0, z = 0;
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }
    bool operator!=(const Vec3& o) const { return !(*this == o); }
};

inline Vec3 sub3(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 add3(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 along3(const Vec3& p, const Vec3& v, double t) { return {p.x + t * v.x, p.y + t * v.y, p.z + t * v.z}; }
inline double dot3(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double dist2(const Vec3& a, const Vec3& b) {
    double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
}
inline double dist3(const Vec3& a, const Vec3& b) { return sqrt(dist2(a, b)); }

struct Box {
    double lo[3], hi[3];
};

inline Box make_bounds(const Vec3& a, const Vec3& b) {
    return {{min(a.x, b.x), min(a.y, b.y), min(a.z, b.z)},
            {max(a.x, b.x), max(a.y, b.y), max(a.z, b.z)}};
}

inline bool nearby(const Box& a, const Box& b, double margin) {
    return a.lo[0] <= b.hi[0] + margin && b.lo[0] <= a.hi[0] + margin &&
           a.lo[1] <= b.hi[1] + margin && b.lo[1] <= a.hi[1] + margin &&
           a.lo[2] <= b.hi[2] + margin && b.lo[2] <= a.hi[2] + margin;
}

inline bool clip_box(const Vec3& a, const Vec3& b, const Box& box, double& lo_out, double& hi_out) {
    double lo = 0.0, hi = 1.0;
    for (int i = 0; i < 3; ++i) {
        double delta = b[i] - a[i];
        if (delta == 0.0) {
            if (a[i] < box.lo[i] || a[i] > box.hi[i]) return false;
        } else {
            double s = (box.lo[i] - a[i]) / delta;
            double t = (box.hi[i] - a[i]) / delta;
            if (s > t) swap(s, t);
            lo = max(lo, s);
            hi = min(hi, t);
            if (lo > hi) return false;
        }
    }
    lo_out = lo;
    hi_out = hi;
    return true;
}

inline double segment_distance2(const Vec3& p, const Vec3& q, const Vec3& a, const Vec3& b) {
    Vec3 u = sub3(q, p), v = sub3(b, a), w = sub3(p, a);
    double uu = dot3(u, u), vv = dot3(v, v), uv = dot3(u, v);
    double uw = dot3(u, w), vw = dot3(v, w);
    double s = 0.0, t = 0.0;
    if (vv == 0.0) {
        s = uu > 0.0 ? clamp(-uw / uu, 0.0, 1.0) : 0.0;
        t = 0.0;
    } else {
        Vec3 cross_uv = {u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
        double den = dot3(cross_uv, cross_uv);
        if (den > 0.0) {
            Vec3 vw_cross = {v.y * w.z - v.z * w.y, v.z * w.x - v.x * w.z, v.x * w.y - v.y * w.x};
            s = clamp(dot3(vw_cross, cross_uv) / den, 0.0, 1.0);
        } else {
            s = 0.0;
        }
        t = (uv * s + vw) / vv;
        if (t < 0.0 || t > 1.0) {
            t = clamp(t, 0.0, 1.0);
            s = uu > 0.0 ? clamp((uv * t - uw) / uu, 0.0, 1.0) : 0.0;
        }
    }
    double x = w.x + s * u.x - t * v.x;
    double y = w.y + s * u.y - t * v.y;
    double z = w.z + s * u.z - t * v.z;
    return x * x + y * y + z * z;
}

inline double segment_box_distance2(const Vec3& a, const Vec3& b, const Box& box) {
    Vec3 v = sub3(b, a);
    double cuts[8];
    int ncuts = 0;
    cuts[ncuts++] = 0.0;
    cuts[ncuts++] = 1.0;
    for (int i = 0; i < 3; ++i) {
        double speed = v[i];
        if (speed != 0.0) {
            double t0 = (box.lo[i] - a[i]) / speed;
            if (t0 > 0.0 && t0 < 1.0) cuts[ncuts++] = t0;
            double t1 = (box.hi[i] - a[i]) / speed;
            if (t1 > 0.0 && t1 < 1.0) cuts[ncuts++] = t1;
        }
    }
    sort(cuts, cuts + ncuts);
    double best = INF;
    for (int c = 0; c + 1 < ncuts; ++c) {
        double lo = cuts[c], hi = cuts[c + 1];
        double mid = 0.5 * (lo + hi);
        double k_arr[3], vv_arr[3];
        int nt = 0;
        double den = 0.0, num = 0.0;
        for (int i = 0; i < 3; ++i) {
            double speed = v[i];
            double x = a[i] + mid * speed;
            if (x < box.lo[i] || x > box.hi[i]) {
                double kv = a[i] - (x < box.lo[i] ? box.lo[i] : box.hi[i]);
                k_arr[nt] = kv;
                vv_arr[nt] = speed;
                den += speed * speed;
                num += kv * speed;
                ++nt;
            }
        }
        double t = den > 0.0 ? clamp(-num / den, lo, hi) : lo;
        double d2 = 0.0;
        for (int j = 0; j < nt; ++j) {
            double val = k_arr[j] + t * vv_arr[j];
            d2 += val * val;
        }
        if (d2 < best) best = d2;
    }
    return best;
}

struct Chord {
    Box bb;
    Vec3 a, b;
    double err;
};

vector<Vec3> clean_points(const vector<Vec3>& points) {
    vector<Vec3> out;
    out.reserve(points.size());
    for (const Vec3& p : points) {
        if (!out.empty() && dist3(out.back(), p) < 0.01) continue;
        if (out.size() >= 2) {
            Vec3 a = sub3(out[out.size() - 1], out[out.size() - 2]);
            Vec3 b = sub3(p, out[out.size() - 1]);
            double ab = dot3(a, b);
            if (ab > 0.0 && ab * ab >= (1.0 - 1e-13) * dot3(a, a) * dot3(b, b)) {
                out.pop_back();
            }
        }
        out.push_back(p);
    }
    if (out.size() > 1 && !points.empty()) {
        out.back() = points.back();
    }
    return out;
}

struct CornerResult {
    bool ok = false;
    double trim = 0.0;
    double err = 0.0;
    vector<Vec3> arc;
};

inline bool eval_corner(const Vec3& a, const Vec3& b, const Vec3& c, double radius,
                        double& trim_out, double& err_out, vector<Vec3>& arc_out) {
    Vec3 v = sub3(b, a), w = sub3(c, b);
    double l = dist3(a, b), m = dist3(b, c);
    if (l <= 0.0 || m <= 0.0) return false;
    Vec3 u = {v.x / l, v.y / l, v.z / l};
    Vec3 vv = {w.x / m, w.y / m, w.z / m};
    double cosine = clamp(dot3(u, vv), -1.0, 1.0);
    if (cosine < -1.0 + 1e-10) return false;
    double sine = sqrt(max(0.0, 1.0 - cosine * cosine));
    arc_out.clear();
    if (sine < 1e-7 || radius == 0.0) {
        trim_out = 0.0;
        err_out = 0.0;
        arc_out.push_back(b);
        return true;
    }
    double trim = radius * sine / (1.0 + cosine);
    if (trim > min(l, m) + 1e-8) return false;
    double theta = atan2(sine, cosine);
    double denom = 2.0 * acos(max(-1.0, 1.0 - 0.035 / radius));
    int cnt = max(1, (int)ceil(theta / denom));
    Vec3 normal = {(vv.x - cosine * u.x) / sine,
                   (vv.y - cosine * u.y) / sine,
                   (vv.z - cosine * u.z) / sine};
    Vec3 first = along3(b, u, -trim);
    arc_out.reserve(cnt + 1);
    arc_out.push_back(first);
    for (int i = 1; i < cnt; ++i) {
        double t = theta * i / cnt;
        Vec3 pt = along3(along3(first, u, radius * sin(t)), normal, radius * (1.0 - cos(t)));
        arc_out.push_back(pt);
    }
    arc_out.push_back(along3(b, vv, trim));
    trim_out = trim;
    err_out = radius * (1.0 - cos(theta / (2.0 * cnt)));
    return true;
}

bool build_pieces(const vector<Vec3>& points, double radius, vector<Chord>& out) {
    out.clear();
    if (points.size() < 2) return false;
    Vec3 last = points[0];
    double prev_trim = 0.0;
    vector<Vec3> arc;
    for (size_t i = 1; i + 1 < points.size(); ++i) {
        double trim = 0.0, err = 0.0;
        if (!eval_corner(points[i - 1], points[i], points[i + 1], radius, trim, err, arc)) {
            return false;
        }
        if (prev_trim + trim > dist3(points[i - 1], points[i]) + 1e-8) {
            return false;
        }
        if (dist3(last, arc[0]) > 1e-9) {
            out.push_back({make_bounds(last, arc[0]), last, arc[0], 0.0});
        }
        for (size_t j = 0; j + 1 < arc.size(); ++j) {
            out.push_back({make_bounds(arc[j], arc[j + 1]), arc[j], arc[j + 1], err});
        }
        last = arc.back();
        prev_trim = trim;
    }
    if (last != points.back()) {
        out.push_back({make_bounds(last, points.back()), last, points.back(), 0.0});
    }
    return !out.empty();
}

double filleted_length(const vector<Vec3>& points, double radius) {
    double len = 0.0;
    for (size_t i = 0; i + 1 < points.size(); ++i) len += dist3(points[i], points[i + 1]);
    if (radius > 0.0) {
        vector<Vec3> arc;
        for (size_t i = 1; i + 1 < points.size(); ++i) {
            double trim = 0.0, err = 0.0;
            if (!eval_corner(points[i - 1], points[i], points[i + 1], radius, trim, err, arc)) return INF;
            len += 2.0 * (radius * atan(trim / radius) - trim);
        }
    }
    return len;
}

struct Cutout {
    int bank; // -1 or 1
    double lo, hi;
};

struct Duct {
    int id;
    string name;
    int axis; // 0 = X (horizontal), 1 = Y (vertical)
    int side; // 1 - axis
    double start, end, center, shift;
    double pitch, slot_width;
    double side_wall_thickness; // -1 if None
    Box box;
    vector<double> slots;
    vector<Cutout> cutouts;
    vector<pair<double, double>> openings[2]; // 0 -> bank -1, 1 -> bank +1
    vector<Box> solids;

    Vec3 point(double u, double offset, double z) const {
        double v = center + offset;
        return axis == 0 ? Vec3{u, v, z} : Vec3{v, u, z};
    }

    double channel_half_width(double wire_radius) const {
        if (side_wall_thickness < 0.0) return 8.0;
        return 12.5 - side_wall_thickness * 0.5 - wire_radius - 0.2;
    }

    bool admits(double station, double wire_radius, int bank_sign) const {
        const auto& ops = openings[bank_sign > 0 ? 1 : 0];
        if (ops.empty()) return false;
        // bisect_right for (station, +inf)
        int lo_i = 0, hi_i = (int)ops.size();
        while (lo_i < hi_i) {
            int mid = (lo_i + hi_i) / 2;
            if (ops[mid].first <= station) lo_i = mid + 1;
            else hi_i = mid;
        }
        int idx = lo_i - 1;
        if (idx < 0) return false;
        double inset = wire_radius + 0.1 - 1e-9;
        double op_lo = ops[idx].first, op_hi = ops[idx].second;
        return (op_lo == start || station >= op_lo + inset) &&
               station <= (op_hi == end ? op_hi : op_hi - inset);
    }
};

struct ObstacleBox {
    string name;
    Box box;
};

struct Lead {
    int duct_id;
    int tier;
    int skipped;
    double outside_x;
    double exposed_len;
    double base_cost;
    vector<Vec3> points;
    vector<Chord> chords;
    vector<Chord> ext_prefix_chords; // chords strictly before the last vertex (not trimmed by entry fillet)
    vector<Chord> reserve_chords;    // exact untrimmed exterior + comb-entry corridor (stops ~0.5mm inside duct wall)
};

struct FittingSpec {
    bool has_fitting = false;
    int side = 1; // 0 = start, 1 = end
    double length = 0.0;
    double radius = 0.0;
    double reach = 0.0;
};

struct FittingResult {
    bool valid = false;
    Vec3 a, b, center;
    double radius = 0.0;
    Chord chord;
};

struct Wire {
    int id;
    string name;
    double diameter;
    double radius;
    double fillet;
    double ceiling;
    Vec3 start, end;
    Vec3 start_dir, end_dir;
    Vec3 start_stem, end_stem;
    string from_dev, to_dev;
    vector<int> allowed_ducts; // empty = all allowed
    vector<int> duct_path;     // empty = any connected path
    FittingSpec fitting;
    vector<Lead> leads[2]; // 0 = start, 1 = end
    vector<int> allowed_mask; // size = n_ducts, 1 if allowed
};

// Exact port of capsule_check.wall_problem (routing = false)
bool duct_wall_ok(const Duct& duct, const vector<Vec3>& points, const vector<Chord>& segments,
                  double r, double fillet, bool allowed) {
    const double stem_margin = 0.5;
    const double comb_low = 24.5, comb_high = 41.5;
    const double low = 16.0, high = 42.0;
    int axis = duct.axis, normal = duct.side;
    double half_t = duct.side_wall_thickness > 0.0 ? duct.side_wall_thickness * 0.5 : 0.0;
    double half_width = duct.channel_half_width(r);

    struct Portal { int sign; double u; double z; };
    vector<Portal> portals;
    for (size_t i = 0; i + 1 < points.size(); ++i) {
        const Vec3& a = points[i];
        const Vec3& b = points[i + 1];
        double delta = b[normal] - a[normal];
        if (delta == 0.0) continue;
        for (int sign : {-1, 1}) {
            double face = duct.center + sign * 12.5;
            double t = (face - a[normal]) / delta;
            if (t < 0.0 || t > 1.0) continue;
            double u = a[axis] + t * (b[axis] - a[axis]);
            double z = a.z + t * (b.z - a.z) - duct.shift;
            if (!(duct.start <= u && u <= duct.end && 12.6 <= z && z <= 52.6)) continue;
            bool in_cutout = false;
            for (const auto& c : duct.cutouts) {
                if (c.bank == sign && c.lo + r + 0.1 <= u && u <= c.hi - r - 0.1) {
                    in_cutout = true;
                    break;
                }
            }
            if (in_cutout) {
                if (!(comb_low <= z && z <= comb_high)) return false;
            } else {
                if (a[axis] != b[axis] || a.z != b.z ||
                    min(fabs(face - a[normal]), fabs(face - b[normal])) < fillet + stem_margin - 1e-8 ||
                    !duct.admits(u, r, sign) ||
                    !(comb_low <= z && z <= comb_high)) {
                    return false;
                }
            }
            portals.push_back({sign, u, a.z});
        }
    }

    for (const auto& seg : segments) {
        if (!nearby(seg.bb, duct.box, r + seg.err + half_t)) continue;
        double t0, t1;
        if (clip_box(seg.a, seg.b, duct.box, t0, t1)) {
            if (!allowed) return false;
            Vec3 v = sub3(seg.b, seg.a);
            Vec3 ends[2] = {along3(seg.a, v, t0), along3(seg.a, v, t1)};
            for (int k = 0; k < 2; ++k) {
                double zh = ends[k].z - duct.shift;
                if (!(low <= zh && zh <= high)) return false;
            }
            for (int sign : {-1, 1}) {
                double limit = duct.center + sign * half_width;
                double n0 = sign * (ends[0][normal] - limit);
                double n1 = sign * (ends[1][normal] - limit);
                if (max(n0, n1) <= 1e-8) continue;
                Vec3 strip[2] = {ends[0], ends[1]};
                if (min(n0, n1) < 0.0) {
                    int inner = n0 < 0.0 ? 0 : 1;
                    strip[inner] = along3(ends[0], sub3(ends[1], ends[0]), n0 / (n0 - n1));
                }
                bool in_cut = false;
                for (const auto& c : duct.cutouts) {
                    if (c.bank == sign &&
                        c.lo <= strip[0][axis] && strip[0][axis] <= c.hi &&
                        comb_low <= strip[0].z - duct.shift && strip[0].z - duct.shift <= comb_high &&
                        c.lo <= strip[1][axis] && strip[1][axis] <= c.hi &&
                        comb_low <= strip[1].z - duct.shift && strip[1].z - duct.shift <= comb_high) {
                        in_cut = true;
                        break;
                    }
                }
                if (!in_cut) {
                    bool in_portal = false;
                    for (const auto& pt : portals) {
                        if (pt.sign == sign &&
                            fabs(strip[0][axis] - pt.u) <= 2.0 && fabs(strip[0].z - pt.z) <= 1.0 &&
                            fabs(strip[1][axis] - pt.u) <= 2.0 && fabs(strip[1].z - pt.z) <= 1.0) {
                            in_portal = true;
                            break;
                        }
                    }
                    if (!in_portal) return false;
                    double face = duct.center + sign * 12.5;
                    if (seg.a[normal] != seg.b[normal] &&
                        min(seg.a[normal], seg.b[normal]) <= face &&
                        face <= max(seg.a[normal], seg.b[normal])) {
                        if (seg.err != 0.0 || seg.a[axis] != seg.b[axis] || seg.a.z != seg.b.z) {
                            return false;
                        }
                    }
                }
            }
        }
        if (seg.bb.lo[normal] > duct.center - 12.5 + r + seg.err + half_t &&
            seg.bb.hi[normal] < duct.center + 12.5 - r - seg.err - half_t &&
            seg.bb.lo[2] > 14.6 + duct.shift + r + seg.err &&
            seg.bb.hi[2] < 44.6 + duct.shift - r - seg.err) {
            continue;
        }
        double thresh2 = (r + seg.err) * (r + seg.err);
        for (const auto& solid : duct.solids) {
            if (nearby(seg.bb, solid, r + seg.err) && segment_box_distance2(seg.a, seg.b, solid) < thresh2) {
                return false;
            }
        }
    }
    return true;
}

bool crossed_covers(const vector<Chord>& segments, const vector<Duct>& ducts) {
    if (segments.empty()) return false;
    double ceiling = -INF;
    for (const auto& s : segments) ceiling = max(ceiling, s.bb.hi[2]);
    for (const auto& d : ducts) {
        double top = d.box.hi[2];
        if (ceiling <= top) continue;
        Box above = {{d.box.lo[0], d.box.lo[1], top}, {d.box.hi[0], d.box.hi[1], ceiling}};
        bool has_start = false;
        Vec3 start_pt{}, last_pt{};
        int k = d.side;
        double width = d.box.hi[k] - d.box.lo[k] - 1e-6;
        for (const auto& s : segments) {
            double t0, t1;
            if (!clip_box(s.a, s.b, above, t0, t1) || t1 - t0 <= 1e-8) {
                has_start = false;
                continue;
            }
            Vec3 dv = sub3(s.b, s.a);
            Vec3 u = along3(s.a, dv, t0), v = along3(s.a, dv, t1);
            if (!has_start || dist3(u, last_pt) > 1e-5) {
                start_pt = u;
                has_start = true;
            }
            last_pt = v;
            if (fabs(v[k] - start_pt[k]) >= width) return true;
        }
    }
    return false;
}

bool stays_in_ducts(const vector<Chord>& segments, const vector<Duct>& ducts) {
    bool entered = false, exited = false;
    pair<double, double> clips[16];
    for (const auto& s : segments) {
        int nc = 0;
        for (const auto& d : ducts) {
            if (!nearby(s.bb, d.box, 0.0)) continue;
            double t0, t1;
            if (clip_box(s.a, s.b, d.box, t0, t1) && t1 - t0 > 1e-8) {
                if (nc < 16) clips[nc++] = {t0, t1};
            }
        }
        sort(clips, clips + nc);
        double covered = 0.0;
        for (int i = 0; i < nc; ++i) {
            double lo = clips[i].first, hi = clips[i].second;
            if (exited || (entered && lo - covered > 1e-7)) return false;
            covered = max(covered, hi);
            entered = true;
        }
        if (entered && covered < 1.0 - 1e-7) exited = true;
    }
    return entered;
}

bool has_self_intersection(const vector<Chord>& segments, double diameter) {
    int n = (int)segments.size();
    vector<double> station(n + 1, 0.0);
    for (int i = 0; i < n; ++i) {
        station[i + 1] = station[i] + dist3(segments[i].a, segments[i].b);
    }
    for (int i = 0; i < n; ++i) {
        const auto& si = segments[i];
        double si_start = station[i];
        for (int j = 0; j < i; ++j) {
            if (si_start - station[j + 1] < 2.0 * diameter) continue;
            const auto& sj = segments[j];
            double thresh = diameter - si.err - sj.err - 1e-8;
            if (thresh > 0.0 && nearby(si.bb, sj.bb, thresh) &&
                segment_distance2(si.a, si.b, sj.a, sj.b) < thresh * thresh) {
                return true;
            }
        }
    }
    return false;
}

int socket_segment_idx(const vector<Chord>& segments, const Vec3& pin, const Vec3& dir) {
    if (segments.empty()) return -1;
    double norm = sqrt(dot3(dir, dir));
    if (norm <= 0.0) return -1;
    Vec3 udir = {dir.x / norm, dir.y / norm, dir.z / norm};
    int idxs[2] = {0, (int)segments.size() - 1};
    for (int k = 0; k < 2; ++k) {
        int idx = idxs[k];
        const auto& seg = segments[idx];
        if (seg.err != 0.0) continue;
        Vec3 a = k == 0 ? seg.a : seg.b;
        Vec3 b = k == 0 ? seg.b : seg.a;
        if (a != pin) continue;
        Vec3 delta = sub3(b, a);
        double len = dot3(delta, udir);
        if (len > 0.0 && dist3(delta, {len * udir.x, len * udir.y, len * udir.z}) < 1e-7) {
            return idx;
        }
    }
    return -1;
}

bool geometry_ok(const vector<Vec3>& points, const Wire& w, const vector<Duct>& ducts,
                 const vector<ObstacleBox>& boxes, const vector<Chord>& segments,
                 bool check_self, double override_r = -1.0) {
    if (segments.empty()) return false;
    double r = override_r > 0.0 ? override_r : w.radius;
    double fillet = override_r > 0.0 ? 0.0 : w.fillet;
    Box env = {{INF, INF, INF}, {-INF, -INF, -INF}};
    for (const auto& p : points) {
        if (p.z + r > w.ceiling) return false;
        for (int k = 0; k < 3; ++k) {
            env.lo[k] = min(env.lo[k], p[k]);
            env.hi[k] = max(env.hi[k], p[k]);
        }
    }
    double margin = r + 0.035;
    for (const auto& d : ducts) {
        double ht = d.side_wall_thickness > 0.0 ? d.side_wall_thickness * 0.5 : 0.0;
        if (!nearby(env, d.box, margin + ht)) continue;
        bool allowed = w.allowed_mask.empty() || w.allowed_mask[d.id] != 0;
        if (!duct_wall_ok(d, points, segments, r, fillet, allowed)) return false;
    }
    int sock0 = socket_segment_idx(segments, w.start, w.start_dir);
    int sock1 = socket_segment_idx(segments, w.end, w.end_dir);
    for (const auto& ob : boxes) {
        if (!nearby(env, ob.box, margin)) continue;
        int ex0 = -1, ex1 = -1;
        if (ob.name == w.from_dev) {
            Box pb = make_bounds(w.start, w.start);
            if (nearby(pb, ob.box, r) && segment_box_distance2(w.start, w.start, ob.box) <= r * r) {
                ex0 = sock0;
            }
        }
        if (ob.name == w.to_dev) {
            Box pb = make_bounds(w.end, w.end);
            if (nearby(pb, ob.box, r) && segment_box_distance2(w.end, w.end, ob.box) <= r * r) {
                ex1 = sock1;
            }
        }
        for (int si = 0; si < (int)segments.size(); ++si) {
            if (si == ex0 || si == ex1) continue;
            const auto& seg = segments[si];
            double rad = r + seg.err;
            if (!nearby(seg.bb, ob.box, rad)) continue;
            if (segment_box_distance2(seg.a, seg.b, ob.box) < rad * rad) return false;
        }
    }
    if (check_self && has_self_intersection(segments, 2.0 * r)) return false;
    return true;
}

// Fast flat 3D Spatial Grid for capsule collision queries
struct SpatialItem {
    int wire_id;
    int serial;
    Box bb;
    Vec3 a, b;
    double rad; // wire_radius + sagitta
};

class SpatialGrid {
public:
    double cell_size = 18.0;
    double ox = -400.0, oy = -450.0, oz = -50.0;
    int nx = 48, ny = 40, nz = 16;
    vector<vector<SpatialItem>> cells;
    vector<vector<int>> wire_cells; // cells touched by wire_id
    int next_serial = 1;
    mutable vector<int> seen_stamp;
    mutable int cur_stamp = 1;

    void init(const Box& world, double csize, int max_wires) {
        cell_size = csize;
        ox = world.lo[0] - 40.0;
        oy = world.lo[1] - 40.0;
        oz = world.lo[2] - 40.0;
        nx = max(1, (int)ceil((world.hi[0] - ox + 40.0) / cell_size));
        ny = max(1, (int)ceil((world.hi[1] - oy + 40.0) / cell_size));
        nz = max(1, (int)ceil((world.hi[2] - oz + 40.0) / cell_size));
        cells.assign(nx * ny * nz, {});
        wire_cells.assign(max_wires + 2, {});
        next_serial = 1;
        seen_stamp.assign(1024, 0);
        cur_stamp = 1;
    }

    inline int cell_index(int ix, int iy, int iz) const {
        return (ix * ny + iy) * nz + iz;
    }

    inline void cell_range(const Box& bb, double pad, int& x0, int& x1, int& y0, int& y1, int& z0, int& z1) const {
        x0 = clamp((int)floor((bb.lo[0] - pad - ox) / cell_size), 0, nx - 1);
        x1 = clamp((int)floor((bb.hi[0] + pad - ox) / cell_size), 0, nx - 1);
        y0 = clamp((int)floor((bb.lo[1] - pad - oy) / cell_size), 0, ny - 1);
        y1 = clamp((int)floor((bb.hi[1] + pad - oy) / cell_size), 0, ny - 1);
        z0 = clamp((int)floor((bb.lo[2] - pad - oz) / cell_size), 0, nz - 1);
        z1 = clamp((int)floor((bb.hi[2] + pad - oz) / cell_size), 0, nz - 1);
    }

    void add_chords(int wire_id, const vector<Chord>& chords, double radius) {
        auto& touched = wire_cells[wire_id];
        for (const auto& ch : chords) {
            int ser = next_serial++;
            double rad = radius + ch.err;
            SpatialItem item{wire_id, ser, ch.bb, ch.a, ch.b, rad};
            int x0, x1, y0, y1, z0, z1;
            cell_range(ch.bb, rad, x0, x1, y0, y1, z0, z1);
            for (int ix = x0; ix <= x1; ++ix)
                for (int iy = y0; iy <= y1; ++iy)
                    for (int iz = z0; iz <= z1; ++iz) {
                        int ci = cell_index(ix, iy, iz);
                        cells[ci].push_back(item);
                        touched.push_back(ci);
                    }
        }
        if ((int)seen_stamp.size() <= next_serial) {
            seen_stamp.resize(next_serial * 2 + 1024, 0);
        }
    }

    void remove_wire(int wire_id) {
        auto& touched = wire_cells[wire_id];
        if (touched.empty()) return;
        sort(touched.begin(), touched.end());
        touched.erase(unique(touched.begin(), touched.end()), touched.end());
        for (int ci : touched) {
            auto& bucket = cells[ci];
            size_t dst = 0;
            for (size_t i = 0; i < bucket.size(); ++i) {
                if (bucket[i].wire_id != wire_id) {
                    if (dst != i) bucket[dst] = bucket[i];
                    ++dst;
                }
            }
            bucket.resize(dst);
        }
        touched.clear();
    }

    inline bool hits_chord(const Chord& ch, double r, int ignore_wire) const {
        double pad = r + ch.err;
        int x0, x1, y0, y1, z0, z1;
        cell_range(ch.bb, pad, x0, x1, y0, y1, z0, z1);
        int st = ++cur_stamp;
        for (int ix = x0; ix <= x1; ++ix)
            for (int iy = y0; iy <= y1; ++iy)
                for (int iz = z0; iz <= z1; ++iz) {
                    const auto& bucket = cells[cell_index(ix, iy, iz)];
                    for (const auto& it : bucket) {
                        if (it.wire_id == ignore_wire || seen_stamp[it.serial] == st) continue;
                        double sum_r = pad + it.rad;
                        if (!nearby(ch.bb, it.bb, sum_r)) continue;
                        seen_stamp[it.serial] = st;
                        if (segment_distance2(ch.a, ch.b, it.a, it.b) < sum_r * sum_r) {
                            return true;
                        }
                    }
                }
        return false;
    }

    bool hits_any(const vector<Chord>& chords, double r, int ignore_wire) const {
        for (const auto& ch : chords) {
            if (hits_chord(ch, r, ignore_wire)) return true;
        }
        return false;
    }

    // Returns overlap score (number of colliding distinct wire pairs per chord, weighted)
    double overlap_cost_chord(const Chord& ch, double r, int ignore_wire,
                              const vector<double>* wire_weight = nullptr) const {
        double pad = r + ch.err;
        int x0, x1, y0, y1, z0, z1;
        cell_range(ch.bb, pad, x0, x1, y0, y1, z0, z1);
        int st = ++cur_stamp;
        uint64_t hit_mask_lo = 0, hit_mask_hi = 0;
        double total = 0.0;
        for (int ix = x0; ix <= x1; ++ix)
            for (int iy = y0; iy <= y1; ++iy)
                for (int iz = z0; iz <= z1; ++iz) {
                    const auto& bucket = cells[cell_index(ix, iy, iz)];
                    for (const auto& it : bucket) {
                        if (it.wire_id == ignore_wire || seen_stamp[it.serial] == st) continue;
                        int wid = it.wire_id;
                        if (wid < 64 && ((hit_mask_lo >> wid) & 1ULL)) continue;
                        if (wid >= 64 && wid < 128 && ((hit_mask_hi >> (wid - 64)) & 1ULL)) continue;
                        double sum_r = pad + it.rad;
                        if (!nearby(ch.bb, it.bb, sum_r)) continue;
                        seen_stamp[it.serial] = st;
                        if (segment_distance2(ch.a, ch.b, it.a, it.b) < sum_r * sum_r) {
                            if (wid < 64) hit_mask_lo |= (1ULL << wid);
                            else if (wid < 128) hit_mask_hi |= (1ULL << (wid - 64));
                            total += (wire_weight && wid < (int)wire_weight->size()) ? (*wire_weight)[wid] : 1.0;
                        }
                    }
                }
        return total;
    }

    double overlap_cost(const vector<Chord>& chords, double r, int ignore_wire,
                        const vector<double>* wire_weight = nullptr) const {
        double total = 0.0;
        for (const auto& ch : chords) {
            total += overlap_cost_chord(ch, r, ignore_wire, wire_weight);
        }
        return total;
    }

    void colliding_wires(const vector<Chord>& chords, double r, int ignore_wire, vector<int>& out_wires) const {
        out_wires.clear();
        uint64_t mask0 = 0, mask1 = 0;
        unordered_set<int> extra;
        for (const auto& ch : chords) {
            double pad = r + ch.err;
            int x0, x1, y0, y1, z0, z1;
            cell_range(ch.bb, pad, x0, x1, y0, y1, z0, z1);
            int st = ++cur_stamp;
            for (int ix = x0; ix <= x1; ++ix)
                for (int iy = y0; iy <= y1; ++iy)
                    for (int iz = z0; iz <= z1; ++iz) {
                        const auto& bucket = cells[cell_index(ix, iy, iz)];
                        for (const auto& it : bucket) {
                            if (it.wire_id == ignore_wire || seen_stamp[it.serial] == st) continue;
                            int wid = it.wire_id;
                            if (wid < 64 && ((mask0 >> wid) & 1ULL)) continue;
                            if (wid >= 64 && wid < 128 && ((mask1 >> (wid - 64)) & 1ULL)) continue;
                            double sum_r = pad + it.rad;
                            if (!nearby(ch.bb, it.bb, sum_r)) continue;
                            seen_stamp[it.serial] = st;
                            if (segment_distance2(ch.a, ch.b, it.a, it.b) < sum_r * sum_r) {
                                if (wid < 64) mask0 |= (1ULL << wid);
                                else if (wid < 128) mask1 |= (1ULL << (wid - 64));
                                else extra.insert(wid);
                            }
                        }
                    }
        }
        for (int i = 0; i < 64; ++i) if ((mask0 >> i) & 1ULL) out_wires.push_back(i);
        for (int i = 0; i < 64; ++i) if ((mask1 >> i) & 1ULL) out_wires.push_back(64 + i);
        for (int w : extra) out_wires.push_back(w);
    }
};

// 3D Voxel History Grid for PathFinder historical congestion
class HistoryGrid {
public:
    double voxel = 6.0;
    double ox = -400.0, oy = -450.0, oz = -50.0;
    int nx = 140, ny = 120, nz = 45;
    vector<float> weight;

    void init(const Box& world, double vox = 6.0) {
        voxel = vox;
        ox = world.lo[0] - 20.0;
        oy = world.lo[1] - 20.0;
        oz = world.lo[2] - 20.0;
        nx = max(1, (int)ceil((world.hi[0] - ox + 20.0) / voxel));
        ny = max(1, (int)ceil((world.hi[1] - oy + 20.0) / voxel));
        nz = max(1, (int)ceil((world.hi[2] - oz + 20.0) / voxel));
        weight.assign((size_t)nx * ny * nz, 0.0f);
    }

    inline int idx(int ix, int iy, int iz) const { return (ix * ny + iy) * nz + iz; }

    void bump_chord(const Chord& ch, float inc) {
        double len = dist3(ch.a, ch.b);
        int steps = max(1, (int)ceil(len / (voxel * 0.75)));
        Vec3 dv = sub3(ch.b, ch.a);
        int prev = -1;
        for (int i = 0; i <= steps; ++i) {
            Vec3 p = along3(ch.a, dv, (double)i / steps);
            int ix = clamp((int)floor((p.x - ox) / voxel), 0, nx - 1);
            int iy = clamp((int)floor((p.y - oy) / voxel), 0, ny - 1);
            int iz = clamp((int)floor((p.z - oz) / voxel), 0, nz - 1);
            int id = idx(ix, iy, iz);
            if (id != prev) {
                weight[id] += inc;
                prev = id;
            }
        }
    }

    double query_chord(const Chord& ch) const {
        double len = dist3(ch.a, ch.b);
        int steps = max(1, (int)ceil(len / voxel));
        Vec3 dv = sub3(ch.b, ch.a);
        double total = 0.0;
        int prev = -1;
        for (int i = 0; i <= steps; ++i) {
            Vec3 p = along3(ch.a, dv, (double)i / steps);
            int ix = clamp((int)floor((p.x - ox) / voxel), 0, nx - 1);
            int iy = clamp((int)floor((p.y - oy) / voxel), 0, ny - 1);
            int iz = clamp((int)floor((p.z - oz) / voxel), 0, nz - 1);
            int id = idx(ix, iy, iz);
            if (id != prev) {
                total += weight[id];
                prev = id;
            }
        }
        return total;
    }

    double query_chords(const vector<Chord>& chords) const {
        double total = 0.0;
        for (const auto& ch : chords) total += query_chord(ch);
        return total;
    }
};

// Exact port of inline_fitting.place
FittingResult place_inline_fitting(const Wire& w, const vector<Vec3>& raw_points,
                                   const vector<Duct>& ducts, const vector<ObstacleBox>& boxes,
                                   const SpatialGrid& fixed_grid, const SpatialGrid& wire_grid,
                                   const HistoryGrid& hist_grid, bool hard_mode,
                                   double present_w, double hist_w, double& best_penalty_out) {
    FittingResult best;
    best_penalty_out = INF;
    if (!w.fitting.has_fitting) {
        best.valid = true;
        best_penalty_out = 0.0;
        return best;
    }
    double flen = w.fitting.length;
    double frad = w.fitting.radius;
    double reach = w.fitting.reach;
    double fillet = w.fillet;
    double jacket = w.radius;

    vector<Vec3> pts = clean_points(raw_points);
    if (w.fitting.side == 1) reverse(pts.begin(), pts.end());
    vector<Chord> pieces;
    if (!build_pieces(pts, fillet, pieces)) return best;

    vector<double> stations(pieces.size() + 1, 0.0);
    for (size_t i = 0; i < pieces.size(); ++i) {
        double ch = dist3(pieces[i].a, pieces[i].b);
        double lmm = pieces[i].err > 0.0
                         ? 2.0 * fillet * asin(min(1.0, ch / (2.0 * fillet)))
                         : ch;
        stations[i + 1] = stations[i] + lmm;
    }

    auto crosses_own = [&](const Chord& sleeve, double center_s) -> bool {
        double clr = frad + jacket;
        double within = flen * 0.5 + 2.0 * clr;
        for (size_t i = 0; i < pieces.size(); ++i) {
            if (stations[i] <= center_s + within && stations[i + 1] >= center_s - within) continue;
            double thresh = clr - pieces[i].err - 1e-8;
            if (thresh > 0.0 && nearby(sleeve.bb, pieces[i].bb, thresh) &&
                segment_distance2(sleeve.a, sleeve.b, pieces[i].a, pieces[i].b) < thresh * thresh) {
                return true;
            }
        }
        return false;
    };

    tuple<double, int, double> best_cost = {INF, 2, INF};
    double margin = 1.5 + flen * 0.5;
    vector<Vec3> ends(2);
    vector<Chord> s_chords(1);

    for (size_t i = 0; i < pieces.size(); ++i) {
        double dist_s = stations[i];
        if (dist_s > reach) break;
        if (pieces[i].err > 0.0) continue;
        double chord_len = stations[i + 1] - dist_s;
        if (chord_len < 2.0 * margin) continue;
        Vec3 dir = sub3(pieces[i].b, pieces[i].a);
        dir = {dir.x / chord_len, dir.y / chord_len, dir.z / chord_len};
        for (double st = margin; st <= chord_len - margin && dist_s + st + flen * 0.5 < reach; st += 2.0) {
            Vec3 center = along3(pieces[i].a, dir, st);
            ends[0] = along3(center, dir, -flen * 0.5);
            ends[1] = along3(center, dir, flen * 0.5);
            s_chords[0] = {make_bounds(ends[0], ends[1]), ends[0], ends[1], 0.0};

            // Quick duct containment check
            bool in_duct = false;
            for (const auto& d : ducts) {
                double t0, t1;
                if (clip_box(ends[0], ends[1], d.box, t0, t1) && t0 == 0.0 && t1 == 1.0) {
                    in_duct = true;
                    break;
                }
            }
            if (fixed_grid.hits_chord(s_chords[0], frad + 0.001, -1)) continue;
            double traffic = 0.0;
            if (hard_mode) {
                if (wire_grid.hits_chord(s_chords[0], frad + 0.001, w.id)) continue;
            } else {
                double ov = wire_grid.overlap_cost_chord(s_chords[0], frad + 0.001, w.id);
                double hc = hist_grid.query_chord(s_chords[0]);
                traffic = present_w * ov + hist_w * hc;
            }
            auto cost = make_tuple(traffic, in_duct ? 0 : 1, dist_s + st);
            if (cost >= best_cost) continue;
            if (crosses_own(s_chords[0], dist_s + st)) continue;
            if (!geometry_ok(ends, w, ducts, boxes, s_chords, false, frad)) continue;

            best_cost = cost;
            best.valid = true;
            best.a = ends[0];
            best.b = ends[1];
            best.center = center;
            best.radius = frad;
            best.chord = s_chords[0];
            best_penalty_out = traffic;
            if (traffic == 0.0 && in_duct) return best;
        }
    }
    return best;
}

// Lattice structure for 3D duct routing
struct JunctionEdge {
    int to_duct;
    int to_station;
    int to_dir; // 0 for -1, 1 for +1
};

struct Lattice {
    bool fine = false;
    vector<vector<double>> stations;
    vector<double> lanes;
    vector<double> heights;
    vector<int> duct_base; // starting node id for each duct
    int total_nodes = 0;
    int n_lanes = 0, n_heights = 0;
    vector<Vec3> node_xyz;
    // joins[duct][station][dir] -> list of JunctionEdge
    vector<vector<array<vector<JunctionEdge>, 2>>> joins;

    inline int encode(int d, int k, int l, int h, int dir) const {
        return duct_base[d] + (((k * n_lanes + l) * n_heights + h) * 2 + dir);
    }

    inline void decode(int id, int& d, int& k, int& l, int& h, int& dir) const {
        d = 0;
        while (d + 1 < (int)duct_base.size() && duct_base[d + 1] <= id) ++d;
        int rem = id - duct_base[d];
        dir = rem & 1; rem >>= 1;
        h = rem % n_heights; rem /= n_heights;
        l = rem % n_lanes; rem /= n_lanes;
        k = rem;
    }

    void build(const vector<Duct>& ducts, double max_r, double typical_fillet, bool fine_mode) {
        fine = fine_mode;
        double edge = INF;
        for (const auto& d : ducts) edge = min(edge, d.channel_half_width(max_r));
        if (!fine_mode) {
            // Use the full legal duct width (up to channel_half_width(max_r)) and full [16.8, 41.4] height!
            // 8 lanes spaced ~2.95mm (> max 2.8mm wire OD) + 10 heights (3 below comb sill + 7 comb/cutout layers)
            double step = min(2.95, (edge - 0.15) / 3.5);
            lanes = {-3.5 * step, -2.5 * step, -1.5 * step, -0.5 * step,
                      0.5 * step,  1.5 * step,  2.5 * step,  3.5 * step};
            heights = {16.8, 19.8, 22.8, 25.55, 28.36, 31.17, 33.98, 36.79, 39.60, 41.40};
        } else {
            // 10 lanes spanning full legal width (step ~2.32mm), 12 heights (8 cutout layers), half-pitch stations
            double step = min(2.32, (edge - 0.10) / 4.5);
            lanes = {-4.5 * step, -3.5 * step, -2.5 * step, -1.5 * step, -0.5 * step,
                      0.5 * step,  1.5 * step,  2.5 * step,  3.5 * step,  4.5 * step};
            heights = {16.6, 19.0, 21.4, 23.6, 25.5, 27.7, 29.9, 32.1, 34.3, 36.6, 39.0, 41.4};
        }
        n_lanes = (int)lanes.size();
        n_heights = (int)heights.size();

        stations.resize(ducts.size());
        duct_base.resize(ducts.size());
        total_nodes = 0;
        for (size_t i = 0; i < ducts.size(); ++i) {
            if (!fine_mode) {
                stations[i] = ducts[i].slots;
            } else {
                vector<double> st = ducts[i].slots;
                for (size_t s = 0; s + 1 < ducts[i].slots.size(); ++s) {
                    st.push_back(0.5 * (ducts[i].slots[s] + ducts[i].slots[s + 1]));
                }
                sort(st.begin(), st.end());
                st.erase(unique(st.begin(), st.end()), st.end());
                stations[i] = std::move(st);
            }
            duct_base[i] = total_nodes;
            total_nodes += (int)stations[i].size() * n_lanes * n_heights * 2;
        }
        node_xyz.resize(total_nodes);
        for (size_t i = 0; i < ducts.size(); ++i) {
            for (int k = 0; k < (int)stations[i].size(); ++k)
                for (int l = 0; l < n_lanes; ++l)
                    for (int h = 0; h < n_heights; ++h) {
                        Vec3 p = ducts[i].point(stations[i][k], lanes[l], heights[h] + ducts[i].shift);
                        node_xyz[encode((int)i, k, l, h, 0)] = p;
                        node_xyz[encode((int)i, k, l, h, 1)] = p;
                    }
        }

        // Build perpendicular duct junctions
        joins.assign(ducts.size(), {});
        for (size_t i = 0; i < ducts.size(); ++i) joins[i].resize(stations[i].size());
        double minimum = max(16.0, 2.0 * typical_fillet + 8.0);
        auto approach_stations = [&](int di, double center, int sign) {
            vector<pair<double, int>> far_s, near_s;
            double inner = typical_fillet + 0.2 - fabs(lanes.back());
            for (int k = 0; k < (int)stations[di].size(); ++k) {
                double d_signed = (stations[di][k] - center) * sign;
                double d_abs = fabs(stations[di][k] - center);
                if (d_signed >= minimum) far_s.push_back({d_abs, k});
                else if (fine_mode && d_signed >= inner) near_s.push_back({d_abs, k});
            }
            sort(far_s.begin(), far_s.end());
            sort(near_s.begin(), near_s.end());
            vector<int> res;
            int lim_far = 2;
            for (int i = 0; i < min((int)far_s.size(), lim_far); ++i) res.push_back(far_s[i].second);
            if (fine_mode) {
                for (int i = 0; i < min((int)near_s.size(), 3); ++i) res.push_back(near_s[i].second);
            }
            return res;
        };

        for (size_t i = 0; i < ducts.size(); ++i) {
            for (size_t j = 0; j < ducts.size(); ++j) {
                if (i == j || ducts[i].axis == ducts[j].axis) continue;
                if (!(ducts[i].start - 12.5 <= ducts[j].center && ducts[j].center <= ducts[i].end + 12.5 &&
                      ducts[j].start - 12.5 <= ducts[i].center && ducts[i].center <= ducts[j].end + 12.5)) {
                    continue;
                }
                for (int sign : {-1, 1}) {
                    auto first = approach_stations((int)i, ducts[j].center, sign);
                    int in_dir = (-sign > 0) ? 1 : 0;
                    for (int other : {-1, 1}) {
                        auto second = approach_stations((int)j, ducts[i].center, other);
                        int out_dir = (other > 0) ? 1 : 0;
                        for (int k : first) {
                            for (int k2 : second) {
                                joins[i][k][in_dir].push_back({(int)j, k2, out_dir});
                            }
                        }
                    }
                }
            }
        }
    }
};

struct Attachment {
    int lead_idx;
    int node_id;
    bool has_mid;
    Vec3 mid_pt;
    double static_len; // length of extension from lead.back() to node_xyz
    vector<Chord> ext_chords; // chords of [lead[-2], lead[-1], (mid), node_xyz]
};

struct RouteSolution {
    bool valid = false;
    vector<Vec3> points;
    vector<Chord> chords;
    FittingResult fitting;
    int start_lead_idx = -1;
    int end_lead_idx = -1;
    double length = INF;
};

struct Solver {
    vector<Duct> ducts;
    vector<ObstacleBox> boxes;
    vector<Wire> wires;
    Box world;
    SpatialGrid fixed_grid;
    SpatialGrid stem_grid;
    SpatialGrid reserved_lead_grid;
    SpatialGrid wire_grid;
    HistoryGrid hist_grid;

    vector<array<int, 2>> pref_lead; // [wid][side] -> preferred non-colliding lead index (-1 if none)

    Lattice coarse_lat, fine_lat;
    // Per-wire cached attachments: attach[wire_id][side][idx]
    vector<array<vector<Attachment>, 2>> coarse_attach;
    vector<array<vector<Attachment>, 2>> fine_attach;
    vector<uint8_t> fine_wire_ready;
    bool fine_built = false;

    vector<RouteSolution> current;
    vector<double> wire_weights;
    vector<array<vector<double>, 2>> lead_hist;

    // Reusable A* buffers
    vector<double> g_score;
    vector<int> parent_node;
    vector<int> src_attach_idx;
    vector<Vec3> parent_mid;
    vector<uint8_t> has_parent_mid;
    vector<int> visited_stamp;
    int astar_stamp = 1;

    void prepare_wire_attachments(const Lattice& lat, int wid, array<vector<Attachment>, 2>& wire_att) {
        const Wire& w = wires[wid];
        for (int side = 0; side < 2; ++side) {
            bool reverse = (side == 1);
            auto& out = wire_att[side];
            out.clear();
            for (int li = 0; li < (int)w.leads[side].size(); ++li) {
                const Lead& lead = w.leads[side][li];
                int di = lead.duct_id;
                if (!w.allowed_mask.empty() && !w.allowed_mask[di]) continue;
                const Duct& d = ducts[di];
                const Vec3& p = lead.points.back();
                const auto& st = lat.stations[di];
                int idx = (int)(lower_bound(st.begin(), st.end(), p[d.axis]) - st.begin());
                int near_l = 0;
                double best_dl = INF;
                for (int l = 0; l < lat.n_lanes; ++l) {
                    double dl = fabs(lat.lanes[l] - (p[d.side] - d.center));
                    if (dl < best_dl) { best_dl = dl; near_l = l; }
                }
                int near_h = 0;
                double best_dh = INF;
                for (int h = 0; h < lat.n_heights; ++h) {
                    double dh = fabs(lat.heights[h] + d.shift - p.z);
                    if (dh < best_dh) { best_dh = dh; near_h = h; }
                }
                int k_lo = max(0, idx - 3);
                int k_hi = min((int)st.size() - 1, idx + 3);
                vector<int> h_opts = {near_h};
                for (int h2 : {0, 1, near_h / 2, lat.n_heights - 1}) {
                    if (h2 >= 0 && h2 < lat.n_heights && h2 != near_h &&
                        find(h_opts.begin(), h_opts.end(), h2) == h_opts.end()) {
                        h_opts.push_back(h2);
                    }
                }
                vector<int> l_opts = {near_l};
                for (int l2 : {lat.n_lanes / 2, 0, lat.n_lanes - 1}) {
                    if (l2 != near_l && find(l_opts.begin(), l_opts.end(), l2) == l_opts.end()) {
                        l_opts.push_back(l2);
                    }
                }

                for (int k = k_lo; k <= k_hi; ++k) {
                    double du = st[k] - p[d.axis];
                    if (fabs(du) < w.fillet + 1.0) continue;
                    int sg = du > 0.0 ? 1 : -1;
                    int dir_sign = reverse ? -sg : sg;
                    int dir_bit = dir_sign > 0 ? 1 : 0;

                    auto try_attach = [&](int l2, int h2, bool use_mid, Vec3 mid_pt) {
                        int nid = lat.encode(di, k, l2, h2, dir_bit);
                        Vec3 nxyz = lat.node_xyz[nid];
                        vector<Vec3> test_pts = lead.points;
                        if (use_mid) test_pts.push_back(mid_pt);
                        test_pts.push_back(nxyz);
                        test_pts = clean_points(test_pts);
                        vector<Chord> ch;
                        if (!build_pieces(test_pts, w.fillet, ch)) return;
                        if (fixed_grid.hits_any(ch, w.radius, -1)) return;
                        if (stem_grid.hits_any(ch, w.radius, wid)) return;
                        if (!geometry_ok(test_pts, w, ducts, boxes, ch, false)) return;
                        vector<Vec3> ext_pts;
                        if (lead.points.size() >= 2) ext_pts.push_back(lead.points[lead.points.size() - 2]);
                        ext_pts.push_back(p);
                        if (use_mid) ext_pts.push_back(mid_pt);
                        ext_pts.push_back(nxyz);
                        ext_pts = clean_points(ext_pts);
                        vector<Chord> ext_ch;
                        if (!build_pieces(ext_pts, w.fillet, ext_ch)) return;
                        double ext_len = use_mid ? (dist3(p, mid_pt) + dist3(mid_pt, nxyz)) : dist3(p, nxyz);
                        out.push_back({li, nid, use_mid, mid_pt, ext_len, std::move(ext_ch)});
                    };

                    try_attach(near_l, near_h, false, {});
                    if (lat.fine && lat.n_lanes / 2 != near_l) try_attach(lat.n_lanes / 2, near_h, false, {});
                    for (int h2 : h_opts) {
                        if (h2 == near_h) continue;
                        for (int l2 : l_opts) {
                            if (!lat.fine && l2 == lat.n_lanes / 2 && l2 != near_l) continue;
                            try_attach(l2, h2, false, {});
                        }
                    }
                    for (int h2 : {0, 1, lat.n_heights - 1}) {
                        if (h2 < 0 || h2 >= lat.n_heights) continue;
                        double lvl = lat.heights[h2] + d.shift;
                        if (fabs(lvl - p.z) < 2.0 * w.fillet + 0.5) continue;
                        try_attach(near_l, h2, true, {p.x, p.y, lvl});
                    }
                }

                // Direct orthogonal corner attachment into an adjacent perpendicular duct ONLY when
                // the lead lands past the outermost same-duct station toward that junction (so no
                // same-duct station exists in the direction of the corner, e.g. W01 near D_L).
                for (int dj = 0; dj < (int)ducts.size(); ++dj) {
                    if (dj == di || ducts[dj].axis == d.axis) continue;
                    if (!w.allowed_mask.empty() && !w.allowed_mask[dj]) continue;
                    const Duct& e = ducts[dj];
                    if (!(d.start - 12.5 <= e.center && e.center <= d.end + 12.5 &&
                          e.start - 12.5 <= d.center && d.center <= e.end + 12.5)) {
                        continue;
                    }
                    bool past_end = (e.center < p[d.axis] && !st.empty() && p[d.axis] - st.front() < w.fillet + 1.0) ||
                                    (e.center > p[d.axis] && !st.empty() && st.back() - p[d.axis] < w.fillet + 1.0);
                    if (!past_end) continue;
                    const auto& st2 = lat.stations[dj];
                    double min_off = max(20.0, 2.0 * w.fillet + 10.0);
                    vector<int> j_lanes = {0, lat.n_lanes - 1};
                    vector<int> j_hs;
                    for (int h2 : {near_h, near_h - 1}) {
                        if (h2 >= 0 && h2 < lat.n_heights && lat.heights[h2] >= 24.5) j_hs.push_back(h2);
                    }
                    double opp_side = (p[d.side] <= d.center) ? (d.center + lat.lanes.back())
                                                              : (d.center + lat.lanes.front());
                    vector<double> t_sides = {p[d.side]};
                    if (fabs(opp_side - p[d.side]) > 2.0) t_sides.push_back(opp_side);
                    for (int out_sign : {-1, 1}) {
                        int best_k2 = -1;
                        double best_ds2 = INF;
                        for (int k2 = 0; k2 < (int)st2.size(); ++k2) {
                            double ds2 = (st2[k2] - d.center) * out_sign;
                            if (ds2 >= min_off && ds2 < best_ds2) {
                                best_ds2 = ds2;
                                best_k2 = k2;
                            }
                        }
                        if (best_k2 < 0) continue;
                        int dir_sign = reverse ? -out_sign : out_sign;
                        int dir_bit = dir_sign > 0 ? 1 : 0;
                        for (int l2 : j_lanes) {
                            for (int h2 : j_hs) {
                                int nid = lat.encode(dj, best_k2, l2, h2, dir_bit);
                                Vec3 nxyz = lat.node_xyz[nid];
                                for (double ts : t_sides) {
                                    Vec3 turn = p;
                                    turn[d.axis] = nxyz[d.axis];
                                    turn[d.side] = ts;
                                    turn.z = nxyz.z;
                                    if (dist3(p, turn) < 2.0 * w.fillet + 0.25) continue;
                                    if (dist3(turn, nxyz) < 2.0 * w.fillet + 0.25) continue;
                                    vector<Vec3> test_pts = lead.points;
                                    test_pts.push_back(turn);
                                    test_pts.push_back(nxyz);
                                    test_pts = clean_points(test_pts);
                                    vector<Chord> ch;
                                    if (!build_pieces(test_pts, w.fillet, ch)) continue;
                                    if (fixed_grid.hits_any(ch, w.radius, -1)) continue;
                                    if (stem_grid.hits_any(ch, w.radius, wid)) continue;
                                    if (!stays_in_ducts(ch, ducts) || crossed_covers(ch, ducts)) continue;
                                    if (!geometry_ok(test_pts, w, ducts, boxes, ch, false)) continue;
                                    vector<Vec3> ext_pts;
                                    if (lead.points.size() >= 2) ext_pts.push_back(lead.points[lead.points.size() - 2]);
                                    ext_pts.push_back(p);
                                    ext_pts.push_back(turn);
                                    ext_pts.push_back(nxyz);
                                    ext_pts = clean_points(ext_pts);
                                    vector<Chord> ext_ch;
                                    if (!build_pieces(ext_pts, w.fillet, ext_ch)) continue;
                                    double ext_len = dist3(p, turn) + dist3(turn, nxyz);
                                    out.push_back({li, nid, true, turn, ext_len, std::move(ext_ch)});
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    void prepare_attachments_for(const Lattice& lat, vector<array<vector<Attachment>, 2>>& attach_table) {
        attach_table.assign(wires.size(), {});
        for (int wid = 0; wid < (int)wires.size(); ++wid) {
            prepare_wire_attachments(lat, wid, attach_table[wid]);
        }
    }

    void ensure_fine_wire(int wid) {
        if (!fine_built) {
            double max_r = 1.4, typ_f = 3.5;
            for (const auto& w : wires) { max_r = max(max_r, w.radius); typ_f = max(typ_f, w.fillet); }
            fine_lat.build(ducts, max_r, typ_f, true);
            fine_attach.assign(wires.size(), {});
            fine_wire_ready.assign(wires.size(), 0);
            fine_built = true;
        }
        if (!fine_wire_ready[wid]) {
            prepare_wire_attachments(fine_lat, wid, fine_attach[wid]);
            fine_wire_ready[wid] = 1;
        }
    }

    void resize_astar_buffers(int n) {
        if ((int)g_score.size() < n) {
            g_score.assign(n, INF);
            parent_node.assign(n, -1);
            src_attach_idx.assign(n, -1);
            parent_mid.assign(n, {});
            has_parent_mid.assign(n, 0);
            visited_stamp.assign(n, 0);
        }
    }

    // Repair overlapping adjacent interior fillets (port of duct_walk._repair_fillet_overlap)
    bool repair_fillet_overlap(const vector<Vec3>& pts, const Wire& w, vector<Vec3>& fixed_out) const {
        double prev_trim = 0.0;
        size_t bad_i = 0;
        vector<Vec3> arc;
        for (size_t i = 1; i + 1 < pts.size(); ++i) {
            double trim = 0.0, err = 0.0;
            if (!eval_corner(pts[i - 1], pts[i], pts[i + 1], w.fillet, trim, err, arc)) {
                bad_i = i;
                break;
            }
            if (prev_trim + trim > dist3(pts[i - 1], pts[i]) + 1e-8) {
                bad_i = i;
                break;
            }
            prev_trim = trim;
        }
        if (bad_i == 0) return false;
        auto test_cand = [&](const vector<Vec3>& cand) -> bool {
            auto cl = clean_points(cand);
            vector<Chord> ch;
            if (!build_pieces(cl, w.fillet, ch)) return false;
            if (fixed_grid.hits_any(ch, w.radius, -1)) return false;
            if (!stays_in_ducts(ch, ducts) || crossed_covers(ch, ducts)) return false;
            if (!geometry_ok(cl, w, ducts, boxes, ch, true)) return false;
            fixed_out = std::move(cl);
            return true;
        };
        for (size_t j : {bad_i - 1, bad_i}) {
            if (j < 2 || j + 2 >= pts.size()) continue;
            Vec3 pt = pts[j];
            bool in_duct = false;
            for (const auto& d : ducts) {
                if (d.box.lo[0] < pt.x && pt.x < d.box.hi[0] &&
                    d.box.lo[1] < pt.y && pt.y < d.box.hi[1] &&
                    d.box.lo[2] < pt.z && pt.z < d.box.hi[2]) {
                    in_duct = true;
                    break;
                }
            }
            if (!in_duct) continue;
            vector<Vec3> without = pts;
            without.erase(without.begin() + j);
            if (test_cand(without)) return true;
            for (int ax = 0; ax < 3; ++ax) {
                for (double delta : {0.2, -0.2, 0.5, -0.5, 1.0, -1.0}) {
                    vector<Vec3> moved = pts;
                    moved[j][ax] += delta;
                    if (test_cand(moved)) return true;
                }
            }
        }
        return false;
    }

    double max_duct_backtrack(const vector<Vec3>& pts) const {
        double worst = 0.0;
        if (pts.size() < 4) return 0.0;
        for (const auto& d : ducts) {
            int ax = d.axis;
            vector<double> run;
            auto flush_run = [&]() {
                if (run.size() >= 3) {
                    double tot = 0.0;
                    for (size_t i = 0; i + 1 < run.size(); ++i) tot += fabs(run[i + 1] - run[i]);
                    worst = max(worst, tot - fabs(run.back() - run.front()));
                }
                run.clear();
            };
            for (const auto& pt : pts) {
                if (d.box.lo[0] <= pt.x && pt.x <= d.box.hi[0] &&
                    d.box.lo[1] <= pt.y && pt.y <= d.box.hi[1] &&
                    d.box.lo[2] <= pt.z && pt.z <= d.box.hi[2]) {
                    run.push_back(pt[ax]);
                } else {
                    flush_run();
                }
            }
            flush_run();
        }
        return worst;
    }

    // reserve_mode: 0 = ignore reserved_lead_grid, 1 = soft penalty (+500 per bumped reserved wire), 2 = hard reject
    RouteSolution route_wire(int wid, bool hard_mode, double present_w, double hist_w,
                             bool fine_mode, int max_expansions = 40000,
                             int max_tier_start = 99, int max_tier_end = 99,
                             double max_ox_start = 1e9, double max_ox_end = 1e9,
                             double lead_weight_scale = 1.0,
                             int reserve_mode = 0,
                             bool allow_uturn = true) {
        const Wire& w = wires[wid];
        if (fine_mode) ensure_fine_wire(wid);
        const Lattice& lat = fine_mode ? fine_lat : coarse_lat;
        const auto& att_start = (fine_mode ? fine_attach : coarse_attach)[wid][0];
        const auto& att_end = (fine_mode ? fine_attach : coarse_attach)[wid][1];
        RouteSolution best_sol;
        double best_total_cost = INF;

        // Pre-score leads on both sides
        array<vector<double>, 2> lead_dyn_cost;
        array<vector<uint8_t>, 2> lead_ok;
        for (int side = 0; side < 2; ++side) {
            int max_t = side == 0 ? max_tier_start : max_tier_end;
            double max_ox = side == 0 ? max_ox_start : max_ox_end;
            const auto& leads = w.leads[side];
            lead_dyn_cost[side].assign(leads.size(), INF);
            lead_ok[side].assign(leads.size(), 0);
            int pref_li = (wid < (int)pref_lead.size()) ? pref_lead[wid][side] : -1;
            for (size_t i = 0; i < leads.size(); ++i) {
                const Lead& L = leads[i];
                if (L.tier > max_t || L.outside_x > max_ox + 1e-6) continue;
                if (!w.duct_path.empty()) {
                    int req = side == 0 ? w.duct_path.front() : w.duct_path.back();
                    if (L.duct_id != req) continue;
                }
                if (stem_grid.hits_any(L.chords, w.radius, wid)) continue;
                if (hard_mode) {
                    // Check only the strictly exterior prefix here; att.ext_chords checks the filleted entry turn!
                    if (wire_grid.hits_any(L.ext_prefix_chords, w.radius, wid)) continue;
                    double res_pen = 0.0;
                    if (reserve_mode == 2) {
                        if (reserved_lead_grid.hits_any(L.ext_prefix_chords, w.radius, wid)) continue;
                    } else if (reserve_mode == 1) {
                        res_pen = 45.0 * reserved_lead_grid.overlap_cost(L.ext_prefix_chords, w.radius, wid);
                    }
                    lead_ok[side][i] = 1;
                    double pref_bonus = ((int)i == pref_li) ? -8.0 : 0.0;
                    lead_dyn_cost[side][i] = max(0.0, L.base_cost * lead_weight_scale + pref_bonus) + res_pen;
                } else {
                    double ov = wire_grid.overlap_cost(L.chords, w.radius, wid, &wire_weights);
                    double hc = hist_grid.query_chords(L.chords) + lead_hist[wid][side][i];
                    lead_ok[side][i] = 1;
                    lead_dyn_cost[side][i] = L.base_cost * lead_weight_scale + present_w * ov + hist_w * hc;
                }
            }
        }

        // 1. Check direct same-duct lead-to-lead connections
        if (w.duct_path.size() <= 1) {
            // Group valid leads by duct
            for (const auto& d : ducts) {
                if (!w.allowed_mask.empty() && !w.allowed_mask[d.id]) continue;
                if (w.duct_path.size() == 1 && w.duct_path[0] != d.id) continue;
                vector<int> sls, els;
                for (int i = 0; i < (int)w.leads[0].size(); ++i)
                    if (lead_ok[0][i] && w.leads[0][i].duct_id == d.id) sls.push_back(i);
                for (int i = 0; i < (int)w.leads[1].size(); ++i)
                    if (lead_ok[1][i] && w.leads[1][i].duct_id == d.id) els.push_back(i);
                if (sls.empty() || els.empty()) continue;
                sort(sls.begin(), sls.end(), [&](int a, int b) { return lead_dyn_cost[0][a] < lead_dyn_cost[0][b]; });
                sort(els.begin(), els.end(), [&](int a, int b) { return lead_dyn_cost[1][a] < lead_dyn_cost[1][b]; });
                int checked = 0;
                for (int si = 0; si < min((int)sls.size(), 18) && checked < 160; ++si) {
                    for (int ei = 0; ei < min((int)els.size(), 18) && checked < 160; ++ei) {
                        int s_idx = sls[si], e_idx = els[ei];
                        double base_c = lead_dyn_cost[0][s_idx] + lead_dyn_cost[1][e_idx];
                        if (base_c >= best_total_cost) break;
                        ++checked;
                        const auto& lp = w.leads[0][s_idx].points;
                        const auto& rp = w.leads[1][e_idx].points;
                        vector<Vec3> pts = lp;
                        pts.insert(pts.end(), rp.rbegin(), rp.rend());
                        pts = clean_points(pts);
                        vector<Chord> ch;
                        if (!build_pieces(pts, w.fillet, ch)) continue;
                        if (fixed_grid.hits_any(ch, w.radius, -1)) continue;
                        if (stem_grid.hits_any(ch, w.radius, wid)) continue;
                        if (hard_mode && wire_grid.hits_any(ch, w.radius, wid)) continue;
                        if (hard_mode && reserve_mode == 2 && reserved_lead_grid.hits_any(ch, w.radius, wid)) continue;
                        if (!stays_in_ducts(ch, ducts) || crossed_covers(ch, ducts)) continue;
                        if (!geometry_ok(pts, w, ducts, boxes, ch, true)) continue;
                        if (!allow_uturn && max_duct_backtrack(pts) > 24.0) continue;
                        double fit_pen = 0.0;
                        FittingResult fit = place_inline_fitting(w, pts, ducts, boxes, fixed_grid, wire_grid, hist_grid, hard_mode, present_w, hist_w, fit_pen);
                        if (!fit.valid) continue;
                        double len = filleted_length(pts, w.fillet);
                        double dyn = 0.0;
                        if (!hard_mode) {
                            dyn = present_w * wire_grid.overlap_cost(ch, w.radius, wid, &wire_weights) +
                                  hist_w * hist_grid.query_chords(ch) + fit_pen;
                        } else if (reserve_mode == 1) {
                            dyn = 25.0 * reserved_lead_grid.overlap_cost(ch, w.radius, wid);
                        }
                        double tc = (w.leads[0][s_idx].base_cost + w.leads[1][e_idx].base_cost) * lead_weight_scale + len + dyn;
                        if (tc < best_total_cost) {
                            best_total_cost = tc;
                            best_sol = {true, std::move(pts), std::move(ch), fit, s_idx, e_idx, len};
                        }
                    }
                }
            }
        }

        // 2. Build target attachment map (node_id -> best target attachments)
        unordered_map<int, vector<pair<double, int>>> targets;
        targets.reserve(256);
        int n_ducts = (int)ducts.size();
        vector<double> d_tlo(n_ducts, INF), d_thi(n_ducts, -INF), d_tmin(n_ducts, INF);
        vector<uint8_t> d_has_target(n_ducts, 0);
        double min_tail = INF;
        for (int ai = 0; ai < (int)att_end.size(); ++ai) {
            const auto& att = att_end[ai];
            if (!lead_ok[1][att.lead_idx]) continue;
            double c = lead_dyn_cost[1][att.lead_idx] + att.static_len;
            if (hard_mode) {
                if (wire_grid.hits_any(att.ext_chords, w.radius, wid)) continue;
                if (reserve_mode == 2 && reserved_lead_grid.hits_any(att.ext_chords, w.radius, wid)) continue;
                if (reserve_mode == 1) c += 25.0 * reserved_lead_grid.overlap_cost(att.ext_chords, w.radius, wid);
            } else {
                c += present_w * wire_grid.overlap_cost(att.ext_chords, w.radius, wid, &wire_weights) +
                     hist_w * hist_grid.query_chords(att.ext_chords);
            }
            auto& vec = targets[att.node_id];
            if (vec.size() < 3) {
                vec.push_back({c, ai});
                sort(vec.begin(), vec.end());
            } else if (c < vec.back().first) {
                vec.back() = {c, ai};
                sort(vec.begin(), vec.end());
            }
            int td, tk, tl, th, tdir;
            lat.decode(att.node_id, td, tk, tl, th, tdir);
            double tu = lat.stations[td][tk];
            d_has_target[td] = 1;
            d_tlo[td] = min(d_tlo[td], tu);
            d_thi[td] = max(d_thi[td], tu);
            d_tmin[td] = min(d_tmin[td], c);
            min_tail = min(min_tail, c);
        }
        if (targets.empty()) return best_sol;

        // Build duct_path transition mask if specified
        vector<int> dp_next(n_ducts, -1);
        bool use_dp = !w.duct_path.empty();
        if (use_dp) {
            for (size_t i = 0; i + 1 < w.duct_path.size(); ++i) {
                dp_next[w.duct_path[i]] = w.duct_path[i + 1];
            }
        }

        // Exact duct-network shortest-path heuristic (backward Dijkstra on duct junctions)
        struct JNode { int d; double u; double dist; };
        vector<JNode> jnodes;
        // One junction point per intersecting (d, e) pair on d
        for (int i = 0; i < n_ducts; ++i) {
            if (!w.allowed_mask.empty() && !w.allowed_mask[i]) continue;
            for (int j = 0; j < n_ducts; ++j) {
                if (i == j || ducts[i].axis == ducts[j].axis) continue;
                if (!w.allowed_mask.empty() && !w.allowed_mask[j]) continue;
                if (ducts[i].start - 12.5 <= ducts[j].center && ducts[j].center <= ducts[i].end + 12.5 &&
                    ducts[j].start - 12.5 <= ducts[i].center && ducts[i].center <= ducts[j].end + 12.5) {
                    jnodes.push_back({i, ducts[j].center, INF});
                }
            }
        }
        int nj = (int)jnodes.size();
        // Seed distances from targets in the same duct
        for (int a = 0; a < nj; ++a) {
            int d = jnodes[a].d;
            if (d_has_target[d]) {
                double u = jnodes[a].u;
                double du = u < d_tlo[d] ? (d_tlo[d] - u) : (u > d_thi[d] ? (u - d_thi[d]) : 0.0);
                jnodes[a].dist = min(jnodes[a].dist, max(0.0, du - 12.5) + d_tmin[d]);
            }
        }
        // Relax across ducts & junctions (Bellman-Ford on tiny graph, nj <= 30)
        for (int rep = 0; rep < nj; ++rep) {
            bool changed = false;
            for (int a = 0; a < nj; ++a) {
                if (jnodes[a].dist >= INF * 0.5) continue;
                for (int b = 0; b < nj; ++b) {
                    if (a == b) continue;
                    // Moving backwards from b to a: forward path goes b -> a
                    if (jnodes[b].d == jnodes[a].d) {
                        double nd = jnodes[a].dist + max(0.0, fabs(jnodes[b].u - jnodes[a].u) - 18.0);
                        if (nd < jnodes[b].dist - 1e-6) { jnodes[b].dist = nd; changed = true; }
                    } else if (ducts[jnodes[b].d].axis != ducts[jnodes[a].d].axis &&
                               fabs(jnodes[b].u - ducts[jnodes[a].d].center) < 1e-6 &&
                               fabs(jnodes[a].u - ducts[jnodes[b].d].center) < 1e-6) {
                        if (!use_dp || dp_next[jnodes[b].d] == jnodes[a].d) {
                            double nd = jnodes[a].dist;
                            if (nd < jnodes[b].dist - 1e-6) { jnodes[b].dist = nd; changed = true; }
                        }
                    }
                }
            }
            if (!changed) break;
        }
        // Precompute per-(duct, station) exact duct heuristic
        vector<vector<double>> st_heur(n_ducts);
        for (int i = 0; i < n_ducts; ++i) {
            int ns = (int)lat.stations[i].size();
            st_heur[i].assign(ns, INF);
            for (int k = 0; k < ns; ++k) {
                double u = lat.stations[i][k];
                double best_h = INF;
                if (d_has_target[i]) {
                    double du = u < d_tlo[i] ? (d_tlo[i] - u) : (u > d_thi[i] ? (u - d_thi[i]) : 0.0);
                    best_h = min(best_h, du + d_tmin[i]);
                }
                for (int a = 0; a < nj; ++a) {
                    if (jnodes[a].d == i && jnodes[a].dist < INF * 0.5) {
                        best_h = min(best_h, max(0.0, fabs(u - jnodes[a].u) - 12.5) + jnodes[a].dist);
                    }
                }
                if (best_h >= INF * 0.5) best_h = min_tail;
                st_heur[i][k] = best_h;
            }
        }

        const double h_weight = hard_mode ? 1.05 : 1.25;
        auto heuristic = [&](int nid) -> double {
            int d, k, l, h, dir;
            lat.decode(nid, d, k, l, h, dir);
            return st_heur[d][k];
        };

        // Initialize A* state
        resize_astar_buffers(lat.total_nodes);
        int st_id = ++astar_stamp;
        using PQItem = pair<double, int>; // (f_score, node_id)
        priority_queue<PQItem, vector<PQItem>, greater<PQItem>> pq;

        for (int ai = 0; ai < (int)att_start.size(); ++ai) {
            const auto& att = att_start[ai];
            if (!lead_ok[0][att.lead_idx]) continue;
            double c = lead_dyn_cost[0][att.lead_idx] + att.static_len;
            if (c + min_tail >= best_total_cost) continue;
            if (hard_mode) {
                if (wire_grid.hits_any(att.ext_chords, w.radius, wid)) continue;
                if (reserve_mode == 2 && reserved_lead_grid.hits_any(att.ext_chords, w.radius, wid)) continue;
                if (reserve_mode == 1) c += 25.0 * reserved_lead_grid.overlap_cost(att.ext_chords, w.radius, wid);
            } else {
                c += present_w * wire_grid.overlap_cost(att.ext_chords, w.radius, wid, &wire_weights) +
                     hist_w * hist_grid.query_chords(att.ext_chords);
            }
            int nid = att.node_id;
            if (visited_stamp[nid] != st_id || c < g_score[nid]) {
                visited_stamp[nid] = st_id;
                g_score[nid] = c;
                parent_node[nid] = -1;
                src_attach_idx[nid] = ai;
                has_parent_mid[nid] = 0;
                pq.push({c + h_weight * heuristic(nid), nid});
            }
        }

        auto get_prev_pt = [&](int u) -> Vec3 {
            if (parent_node[u] >= 0) {
                return has_parent_mid[u] ? parent_mid[u] : lat.node_xyz[parent_node[u]];
            }
            const auto& att = att_start[src_attach_idx[u]];
            if (att.has_mid) return att.mid_pt;
            return w.leads[0][att.lead_idx].points.back();
        };

        vector<Vec3> arc_buf;
        vector<Chord> elbow_buf;
        int expansions = 0;
        int target_checks = 0;
        int dbg_tpop = 0, dbg_fgeo = 0, dbg_fwire = 0, dbg_ffit = 0;
        const bool dbg_rw = (getenv("PF_DEBUG") != nullptr && hard_mode);

        auto relax = [&](int u, int v, double g_u, bool use_mid, const Vec3& mid_pt, double extra_pen) {
            const Vec3& a = lat.node_xyz[u];
            const Vec3& b = lat.node_xyz[v];
            double elen = use_mid ? (dist3(a, mid_pt) + dist3(mid_pt, b)) : dist3(a, b);
            double new_g = g_u + elen + extra_pen;
            if (new_g + min_tail >= best_total_cost) return;
            if (visited_stamp[v] == st_id && new_g >= g_score[v] - 1e-9) return;

            // Check corner at u: (prev_pt, a, first_next)
            Vec3 prev = get_prev_pt(u);
            Vec3 first_next = use_mid ? mid_pt : b;
            double trim = 0.0, err = 0.0;
            if (dist3(prev, a) > 0.01 && dist3(a, first_next) > 0.01) {
                if (!eval_corner(prev, a, first_next, w.fillet, trim, err, arc_buf)) return;
                if (trim >= min(dist3(a, prev), dist3(a, first_next)) - 0.001) return;
                if (arc_buf.size() >= 2) {
                    for (size_t i = 0; i + 1 < arc_buf.size(); ++i) {
                        Chord c_arc{make_bounds(arc_buf[i], arc_buf[i + 1]), arc_buf[i], arc_buf[i + 1], err};
                        if (fixed_grid.hits_chord(c_arc, w.radius, -1)) return;
                        if (hard_mode && wire_grid.hits_chord(c_arc, w.radius, wid)) return;
                    }
                }
            }

            if (!use_mid) {
                Chord edge_ch{make_bounds(a, b), a, b, 0.0};
                if (fixed_grid.hits_chord(edge_ch, w.radius, -1)) return;
                if (hard_mode) {
                    if (wire_grid.hits_chord(edge_ch, w.radius, wid)) return;
                } else {
                    double ov = wire_grid.overlap_cost_chord(edge_ch, w.radius, wid, &wire_weights);
                    double hc = hist_grid.query_chord(edge_ch);
                    new_g += present_w * ov + hist_w * hc;
                }
            } else {
                vector<Vec3> tri = clean_points({a, mid_pt, b});
                if (!build_pieces(tri, w.fillet, elbow_buf)) return;
                if (fixed_grid.hits_any(elbow_buf, w.radius, -1)) return;
                if (!geometry_ok(tri, w, ducts, boxes, elbow_buf, false)) return;
                if (hard_mode) {
                    if (wire_grid.hits_any(elbow_buf, w.radius, wid)) return;
                } else {
                    double ov = wire_grid.overlap_cost(elbow_buf, w.radius, wid, &wire_weights);
                    double hc = hist_grid.query_chords(elbow_buf);
                    new_g += present_w * ov + hist_w * hc;
                }
            }

            if (new_g + min_tail >= best_total_cost) return;
            if (visited_stamp[v] == st_id && new_g >= g_score[v] - 1e-9) return;
            visited_stamp[v] = st_id;
            g_score[v] = new_g;
            parent_node[v] = u;
            src_attach_idx[v] = src_attach_idx[u];
            has_parent_mid[v] = use_mid ? 1 : 0;
            parent_mid[v] = mid_pt;
            pq.push({new_g + h_weight * heuristic(v), v});
        };

        int max_target_tries = w.fitting.has_fitting ? 32 : (!allow_uturn ? 48 : 12);
        while (!pq.empty()) {
            auto [f_val, u] = pq.top();
            pq.pop();
            if (best_sol.valid && f_val >= best_total_cost * h_weight) break;
            if (visited_stamp[u] != st_id) continue;
            double g_u = g_score[u];
            if (f_val - h_weight * heuristic(u) > g_u + 1e-6) continue;
            if (++expansions > max_expansions) break;

            // Check if u is a target node
            auto tit = targets.find(u);
            if (tit != targets.end()) {
                // Reconstruct lattice chain
                vector<Vec3> mid_chain;
                int cur = u;
                while (parent_node[cur] >= 0) {
                    mid_chain.push_back(lat.node_xyz[cur]);
                    if (has_parent_mid[cur]) mid_chain.push_back(parent_mid[cur]);
                    cur = parent_node[cur];
                }
                mid_chain.push_back(lat.node_xyz[cur]);
                const auto& satt = att_start[src_attach_idx[u]];
                if (satt.has_mid) mid_chain.push_back(satt.mid_pt);
                reverse(mid_chain.begin(), mid_chain.end());

                const auto& start_lead = w.leads[0][satt.lead_idx];
                for (const auto& [suf_cost, eai] : tit->second) {
                    if (g_u + suf_cost >= best_total_cost) break;
                    ++dbg_tpop;
                    const auto& eatt = att_end[eai];
                    const auto& end_lead = w.leads[1][eatt.lead_idx];

                    vector<Vec3> pts = start_lead.points;
                    pts.insert(pts.end(), mid_chain.begin(), mid_chain.end());
                    if (eatt.has_mid) pts.push_back(eatt.mid_pt);
                    pts.insert(pts.end(), end_lead.points.rbegin(), end_lead.points.rend());
                    pts = clean_points(pts);

                    vector<Chord> ch;
                    bool ok = build_pieces(pts, w.fillet, ch) &&
                              !fixed_grid.hits_any(ch, w.radius, -1) &&
                              stays_in_ducts(ch, ducts) &&
                              !crossed_covers(ch, ducts) &&
                              geometry_ok(pts, w, ducts, boxes, ch, true);
                    if (!ok) {
                        vector<Vec3> repaired;
                        if (repair_fillet_overlap(pts, w, repaired)) {
                            pts = std::move(repaired);
                            ok = build_pieces(pts, w.fillet, ch);
                        }
                    }
                    if (!ok) { ++dbg_fgeo; continue; }
                    if (!allow_uturn && max_duct_backtrack(pts) > 24.0) { ++dbg_fgeo; continue; }
                    if (hard_mode && wire_grid.hits_any(ch, w.radius, wid)) { ++dbg_fwire; continue; }
                    if (hard_mode && reserve_mode == 2 && reserved_lead_grid.hits_any(ch, w.radius, wid)) { ++dbg_fwire; continue; }

                    double fit_pen = 0.0;
                    FittingResult fit = place_inline_fitting(
                        w, pts, ducts, boxes, fixed_grid, wire_grid, hist_grid,
                        hard_mode, present_w, hist_w, fit_pen);
                    if (!fit.valid) {
                        ++dbg_ffit;
                        ++target_checks;
                        continue;
                    }
                    double total_c = g_u + suf_cost + fit_pen;
                    if (total_c < best_total_cost) {
                        best_total_cost = total_c;
                        best_sol = {true, std::move(pts), std::move(ch), fit,
                                    satt.lead_idx, eatt.lead_idx,
                                    filleted_length(pts, w.fillet)};
                        // In hard mode without fitting penalty, first valid optimum is optimal
                        if (hard_mode && fit_pen == 0.0) return best_sol;
                    }
                    if (++target_checks >= max_target_tries) break;
                }
                if (best_sol.valid && target_checks >= max_target_tries) break;
            }

            // Expand neighbors of u
            int di, k, l, h, dir_bit;
            lat.decode(u, di, k, l, h, dir_bit);
            int sg = dir_bit ? 1 : -1;
            int n_st = (int)lat.stations[di].size();

            // 1. Along-duct moves (step 1 and 2)
            for (int step = 1; step <= (fine_mode ? 3 : 2); ++step) {
                int k2 = k + sg * step;
                if (k2 < 0 || k2 >= n_st) continue;
                static const pair<int, int> s1[] = {{0, 0}, {-1, 0}, {1, 0}, {0, 1}, {0, -1}};
                static const pair<int, int> s2[] = {{-1, -1}, {1, -1}, {-1, 1}, {1, 1}, {0, 2}, {0, -2}, {-2, 0}, {2, 0}};
                static const pair<int, int> s3[] = {{0, 0}, {-1, 0}, {1, 0}, {0, 1}, {0, -1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 1}, {-2, 0}, {2, 0}, {0, 2}, {0, -2}};
                const pair<int, int>* arr = (step == 1) ? s1 : (step == 2 ? s2 : s3);
                int narr = (step == 1) ? 5 : (step == 2 ? 8 : 13);
                for (int si = 0; si < narr; ++si) {
                    int l2 = l + arr[si].first;
                    int h2 = h + arr[si].second;
                    if (l2 < 0 || l2 >= lat.n_lanes || h2 < 0 || h2 >= lat.n_heights) continue;
                    // Smoothness penalty + center-of-duct trunk bias (AGENTS.md: 长距离沿槽走线优先靠槽中部):
                    // For ordinary wires, gently steer long runs away from the comb-entry curtain so comb teeth
                    // stay open. Disable wall_pen for inline-fitted wires so straight sleeve segments stay intact.
                    double change_pen = (l2 != l || h2 != h) ? 2.2 : 0.0;
                    double wall_pen = 0.0;
                    if (!w.fitting.has_fitting && lat.heights[h2] >= 24.5) {
                        if (l2 == 0 || l2 == lat.n_lanes - 1) wall_pen = 1.2 * step;
                        else if (l2 == 1 || l2 == lat.n_lanes - 2) wall_pen = 0.3 * step;
                    }
                    relax(u, lat.encode(di, k2, l2, h2, dir_bit), g_u, false, {}, change_pen + wall_pen);
                }
            }

            // 2. Same-direction cross-channel step inside duct.
            // Penalize 180-degree reversals (+140 mm) during initial/RRR routing to preserve
            // 100% completion rate, then Phase 3b strictly unwinds all residual hairpins with allow_uturn=false.
            double uturn_pen = 140.0;
            int edge_l[2] = {0, lat.n_lanes - 1};
            int edge_h[2] = {0, lat.n_heights - 1};
            for (int l2 : edge_l) {
                if (l2 == l) continue;
                int v0 = lat.encode(di, k, l2, h, 0);
                if (dist3(lat.node_xyz[u], lat.node_xyz[v0]) < 2.0 * w.fillet + 0.25) continue;
                relax(u, lat.encode(di, k, l2, h, dir_bit), g_u, false, {}, 6.0);
                if (allow_uturn) relax(u, lat.encode(di, k, l2, h, 1 - dir_bit), g_u, false, {}, uturn_pen);
            }
            for (int h2 : edge_h) {
                if (h2 == h) continue;
                int v0 = lat.encode(di, k, l, h2, 0);
                if (dist3(lat.node_xyz[u], lat.node_xyz[v0]) < 2.0 * w.fillet + 0.25) continue;
                relax(u, lat.encode(di, k, l, h2, dir_bit), g_u, false, {}, 6.0);
                if (allow_uturn) relax(u, lat.encode(di, k, l, h2, 1 - dir_bit), g_u, false, {}, uturn_pen);
            }

            // 3. Perpendicular duct junction turns
            if (lat.heights[h] >= 24.5) {
                const Duct& d = ducts[di];
                for (const auto& je : lat.joins[di][k][dir_bit]) {
                    if (!w.allowed_mask.empty() && !w.allowed_mask[je.to_duct]) continue;
                    if (use_dp && dp_next[di] != je.to_duct) continue;
                    const Duct& e = ducts[je.to_duct];
                    int h_lo = max(0, h - (fine_mode ? 2 : 1));
                    int h_hi = min(lat.n_heights - 1, h + (fine_mode ? 2 : 1));
                    for (int l2 = 0; l2 < lat.n_lanes; ++l2) {
                        for (int h2 = h_lo; h2 <= h_hi; ++h2) {
                            if (lat.heights[h2] < 24.5) continue;
                            int v = lat.encode(je.to_duct, je.to_station, l2, h2, je.to_dir);
                            Vec3 turn = lat.node_xyz[u];
                            const Vec3& target = lat.node_xyz[v];
                            turn[d.axis] = target[d.axis];
                            int out_sg = je.to_dir ? 1 : -1;
                            double in_len = (turn[d.axis] - lat.node_xyz[u][d.axis]) * sg;
                            double out_len = (target[e.axis] - turn[e.axis]) * out_sg;
                            if (min(in_len, out_len) < w.fillet + 0.2) continue;
                            double pen = (h2 != h ? 2.5 : 0.0);
                            relax(u, v, g_u, true, turn, pen);
                        }
                    }
                }
            }
        }
        if (dbg_rw && !best_sol.valid) {
            int ok_s = 0, ok_e = 0;
            for (auto x : lead_ok[0]) ok_s += x;
            for (auto x : lead_ok[1]) ok_e += x;
            cerr << "    [RW " << w.name << "] ok_leads=(" << ok_s << "," << ok_e
                 << ") targets=" << targets.size() << " exp=" << expansions
                 << " tpop=" << dbg_tpop << " fgeo=" << dbg_fgeo
                 << " fwire=" << dbg_fwire << " ffit=" << dbg_ffit << "\n";
        }
        return best_sol;
    }

    void install_wire(int wid, const RouteSolution& sol) {
        wire_grid.remove_wire(wid);
        reserved_lead_grid.remove_wire(wid);
        current[wid] = sol;
        if (sol.valid) {
            wire_grid.add_chords(wid, sol.chords, wires[wid].radius);
            if (wires[wid].fitting.has_fitting && sol.fitting.valid) {
                vector<Chord> fc = {sol.fitting.chord};
                wire_grid.add_chords(wid, fc, sol.fitting.radius + 0.002);
            }
        }
    }

    void uninstall_wire(int wid) {
        wire_grid.remove_wire(wid);
        current[wid].valid = false;
    }

    // Collect all currently colliding wire pairs
    vector<pair<int, vector<int>>> find_all_conflicts() const {
        vector<pair<int, vector<int>>> res;
        vector<int> hits, fhits;
        for (int wid = 0; wid < (int)wires.size(); ++wid) {
            if (!current[wid].valid) continue;
            wire_grid.colliding_wires(current[wid].chords, wires[wid].radius, wid, hits);
            if (wires[wid].fitting.has_fitting && current[wid].fitting.valid) {
                vector<Chord> fc = {current[wid].fitting.chord};
                wire_grid.colliding_wires(fc, current[wid].fitting.radius + 0.001, wid, fhits);
                for (int h : fhits) {
                    if (find(hits.begin(), hits.end(), h) == hits.end()) hits.push_back(h);
                }
            }
            if (!hits.empty()) res.push_back({wid, hits});
        }
        return res;
    }

    vector<RouteSolution> initial_routes;
    int run_seed = 0;
    double solve_time_cap = 11.0;

    void solve() {
        auto t_start = chrono::steady_clock::now();
        int n = (int)wires.size();
        current.assign(n, {});
        wire_weights.assign(n, 1.0);
        lead_hist.assign(n, {});
        for (int i = 0; i < n; ++i) {
            wire_weights[i] = wires[i].fitting.has_fitting ? 1.8 : 1.0;
            lead_hist[i][0].assign(wires[i].leads[0].size(), 0.0);
            lead_hist[i][1].assign(wires[i].leads[1].size(), 0.0);
        }

        // Build coarse lattice & attachments
        double max_r = 1.4, typ_f = 3.5;
        for (const auto& w : wires) { max_r = max(max_r, w.radius); typ_f = max(typ_f, w.fillet); }
        coarse_lat.build(ducts, max_r, typ_f, false);
        prepare_attachments_for(coarse_lat, coarse_attach);

        auto t_prep = chrono::steady_clock::now();
        cerr << "C++ lattice & attachments: " << fixed << setprecision(2)
             << chrono::duration<double>(t_prep - t_start).count()
             << "s (nodes=" << coarse_lat.total_nodes << ")\n";

        // Install any warm-start routes passed from Python (verified 0-overlap)
        int warm_count = 0;
        if ((int)initial_routes.size() == n) {
            for (int i = 0; i < n; ++i) {
                if (initial_routes[i].valid) {
                    install_wire(i, initial_routes[i]);
                    ++warm_count;
                }
            }
        }

        // Stage A: Joint Non-Colliding Terminal-Lead Allocation & Reservation (FlexPA-style)
        // Guarantees adjacent pins on dense connectors (front/side/facing) reserve mutually
        // collision-free exterior + comb-entry corridors BEFORE duct trunk routing!
        pref_lead.assign(n, {-1, -1});
        {
            auto t_pa = chrono::steady_clock::now();
            int n_ends = 2 * n;
            SpatialGrid end_grid;
            end_grid.init(world, 18.0, max(1, n_ends));

            // Identify which leads have at least one valid coarse attachment (or same-duct pair)
            vector<vector<int>> cands(n_ends);
            vector<Vec3> end_pin(n_ends);
            vector<double> end_rad(n_ends, 1.0);
            vector<uint8_t> end_active(n_ends, 0);
            for (int wid = 0; wid < n; ++wid) {
                if (current[wid].valid) continue; // warm-started wire already in wire_grid
                const Wire& w = wires[wid];
                uint64_t sd_mask = 0, ed_mask = 0;
                for (const auto& L : w.leads[0]) if (L.duct_id < 64) sd_mask |= (1ULL << L.duct_id);
                for (const auto& L : w.leads[1]) if (L.duct_id < 64) ed_mask |= (1ULL << L.duct_id);
                uint64_t shared_mask = sd_mask & ed_mask;

                for (int side = 0; side < 2; ++side) {
                    int eid = 2 * wid + side;
                    end_active[eid] = 1;
                    end_pin[eid] = (side == 0) ? w.start : w.end;
                    end_rad[eid] = w.radius;
                    vector<uint8_t> has_att(w.leads[side].size(), 0);
                    for (const auto& att : coarse_attach[wid][side]) {
                        has_att[att.lead_idx] = 1;
                    }
                    for (int li = 0; li < (int)w.leads[side].size(); ++li) {
                        const Lead& L = w.leads[side][li];
                        if (!w.duct_path.empty()) {
                            int req = (side == 0) ? w.duct_path.front() : w.duct_path.back();
                            if (L.duct_id != req) continue;
                        }
                        bool can_direct = (w.duct_path.size() <= 1 && L.duct_id < 64 && ((shared_mask >> L.duct_id) & 1ULL));
                        if (!has_att[li] && !can_direct) continue;
                        if (stem_grid.hits_any(L.chords, w.radius, wid)) continue;
                        const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                        if (wire_grid.hits_any(rch, w.radius, wid)) continue;
                        cands[eid].push_back(li);
                    }
                    // cands are already mostly sorted by (tier, skipped, base_cost)
                    sort(cands[eid].begin(), cands[eid].end(), [&](int a, int b) {
                        return w.leads[side][a].base_cost < w.leads[side][b].base_cost;
                    });
                }
            }

            // Count nearby active pins (within 30mm) so dense connector clusters go first
            vector<int> neighbor_cnt(n_ends, 0);
            for (int a = 0; a < n_ends; ++a) {
                if (!end_active[a]) continue;
                for (int b = a + 1; b < n_ends; ++b) {
                    if (!end_active[b]) continue;
                    if (dist2(end_pin[a], end_pin[b]) <= 30.0 * 30.0) {
                        ++neighbor_cnt[a];
                        ++neighbor_cnt[b];
                    }
                }
            }

            vector<int> chosen(n_ends, -1);
            auto install_end = [&](int eid, int li) {
                end_grid.remove_wire(eid);
                chosen[eid] = li;
                if (li >= 0) {
                    const Lead& L = wires[eid / 2].leads[eid & 1][li];
                    const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                    end_grid.add_chords(eid, rch, end_rad[eid]);
                }
            };

            vector<int> end_order;
            for (int e = 0; e < n_ends; ++e) if (end_active[e] && !cands[e].empty()) end_order.push_back(e);
            sort(end_order.begin(), end_order.end(), [&](int a, int b) {
                bool fa = (a & 1 ? wires[a / 2].end_dir.z : wires[a / 2].start_dir.z) > 0.9;
                bool fb = (b & 1 ? wires[b / 2].end_dir.z : wires[b / 2].start_dir.z) > 0.9;
                if (fa != fb) return fa > fb;
                if (neighbor_cnt[a] != neighbor_cnt[b]) return neighbor_cnt[a] > neighbor_cnt[b];
                if (cands[a].size() != cands[b].size()) return cands[a].size() < cands[b].size();
                return end_rad[a] > end_rad[b];
            });

            vector<int> unalloc;
            for (int e : end_order) {
                int wid = e / 2, side = e & 1;
                int picked = -1;
                for (int li : cands[e]) {
                    const Lead& L = wires[wid].leads[side][li];
                    const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                    if (!end_grid.hits_any(rch, end_rad[e], e)) {
                        picked = li;
                        break;
                    }
                }
                if (picked >= 0) install_end(e, picked);
                else unalloc.push_back(e);
            }

            // Fast conflict-directed RRR on unallocated terminal ends (takes a few ms)
            mt19937 pa_rng(1337);
            vector<int> pa_rip(n_ends, 0);
            vector<int> hits_buf;
            for (int step = 0; step < 600 && !unalloc.empty(); ++step) {
                int idx = step % (int)unalloc.size();
                int e = unalloc[idx];
                int wid = e / 2, side = e & 1;
                // First check if a clear lead opened up
                int clear_li = -1;
                for (int li : cands[e]) {
                    const Lead& L = wires[wid].leads[side][li];
                    const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                    if (!end_grid.hits_any(rch, end_rad[e], e)) { clear_li = li; break; }
                }
                if (clear_li >= 0) {
                    install_end(e, clear_li);
                    unalloc.erase(unalloc.begin() + idx);
                    continue;
                }
                // Pick candidate lead with fewest/cheapest blockers
                int best_li = -1;
                double best_sc = INF;
                vector<int> best_hits;
                for (int li : cands[e]) {
                    const Lead& L = wires[wid].leads[side][li];
                    const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                    end_grid.colliding_wires(rch, end_rad[e], e, hits_buf);
                    if (hits_buf.empty() || hits_buf.size() > 4) continue;
                    double sc = 100.0 * hits_buf.size() + 0.05 * L.base_cost + (pa_rng() % 100) * 0.01;
                    for (int h : hits_buf) sc += 20.0 * pa_rip[h];
                    if (sc < best_sc) {
                        best_sc = sc;
                        best_li = li;
                        best_hits = hits_buf;
                    }
                }
                if (best_li < 0) continue;
                vector<int> saved_li;
                for (int h : best_hits) {
                    saved_li.push_back(chosen[h]);
                    install_end(h, -1);
                }
                install_end(e, best_li);
                vector<int> failed_h;
                for (int h : best_hits) {
                    int hw = h / 2, hs = h & 1;
                    int h_pick = -1;
                    for (int li : cands[h]) {
                        const Lead& L = wires[hw].leads[hs][li];
                        const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                        if (!end_grid.hits_any(rch, end_rad[h], h)) { h_pick = li; break; }
                    }
                    if (h_pick >= 0) install_end(h, h_pick);
                    else failed_h.push_back(h);
                }
                if (failed_h.empty()) {
                    for (int h : best_hits) ++pa_rip[h];
                    unalloc.erase(unalloc.begin() + idx);
                } else if (failed_h.size() == 1) {
                    int kicked = failed_h[0];
                    ++pa_rip[kicked];
                    unalloc.erase(unalloc.begin() + idx);
                    unalloc.push_back(kicked);
                } else {
                    install_end(e, -1);
                    for (size_t i = 0; i < best_hits.size(); ++i) install_end(best_hits[i], saved_li[i]);
                    for (int h : best_hits) ++pa_rip[h];
                }
            }

            // One quick polish pass to tighten outside_x / base_cost on allocated leads
            for (int e : end_order) {
                if (chosen[e] < 0) continue;
                int wid = e / 2, side = e & 1;
                int old_li = chosen[e];
                double old_c = wires[wid].leads[side][old_li].base_cost;
                install_end(e, -1);
                int best_li = old_li;
                for (int li : cands[e]) {
                    const Lead& L = wires[wid].leads[side][li];
                    if (L.base_cost >= old_c - 0.5) break;
                    const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                    if (!end_grid.hits_any(rch, end_rad[e], e)) {
                        best_li = li;
                        break;
                    }
                }
                install_end(e, best_li);
            }

            // Commit allocated leads to pref_lead & reserved_lead_grid ONLY for front/side-facing
            // connector ends (e.g. OPT1/LJ1), using strictly exterior L.ext_prefix_chords!
            int reserved_cnt = 0;
            for (int e = 0; e < n_ends; ++e) {
                if (chosen[e] >= 0) {
                    int wid = e / 2, side = e & 1;
                    pref_lead[wid][side] = chosen[e];
                    const Wire& w = wires[wid];
                    const Vec3& dir = (side == 0) ? w.start_dir : w.end_dir;
                    bool tight_end = (dir.z > 0.9 || fabs(dir.x) > 0.9);
                    const Lead& L = w.leads[side][chosen[e]];
                    if (tight_end && !L.ext_prefix_chords.empty()) {
                        reserved_lead_grid.add_chords(wid, L.ext_prefix_chords, w.radius);
                        ++reserved_cnt;
                    }
                }
            }
            cerr << "Stage A pin-access allocation: " << reserved_cnt << "/" << end_order.size()
                 << " front/side ends reserved in " << fixed << setprecision(3)
                 << chrono::duration<double>(chrono::steady_clock::now() - t_pa).count() << "s\n";
        }

        // Smart bin-packing order: fitted sleeves first, then thick wires (2.8mm -> 1.8mm),
        // with deterministic seed-controlled strategy diversity across parallel workers!
        mt19937 rng(42 + 1009 * run_seed);
        vector<double> rand_tie(n, 0.0);
        int strat = run_seed % 4;
        if (run_seed > 0) {
            uniform_real_distribution<double> u01(0.0, 1.0);
            for (int i = 0; i < n; ++i) rand_tie[i] = u01(rng);
        }
        vector<int> order(n);
        iota(order.begin(), order.end(), 0);
        sort(order.begin(), order.end(), [&](int a, int b) {
            bool fa = wires[a].fitting.has_fitting, fb = wires[b].fitting.has_fitting;
            if (fa != fb) return fa > fb;
            if (fa && fb) {
                // Always route tightest/longest fitted wires first so far pins aren't blocked by near pins
                if (fabs(wires[a].diameter - wires[b].diameter) > 0.05)
                    return wires[a].diameter > wires[b].diameter;
                return dist3(wires[a].start, wires[a].end) > dist3(wires[b].start, wires[b].end);
            }
            if (strat == 3) {
                bool front_a = (wires[a].start_dir.z > 0.9 || wires[a].end_dir.z > 0.9);
                bool front_b = (wires[b].start_dir.z > 0.9 || wires[b].end_dir.z > 0.9);
                if (front_a != front_b) return front_a > front_b;
            }
            if (fabs(wires[a].diameter - wires[b].diameter) > 0.05)
                return wires[a].diameter > wires[b].diameter;
            if (strat == 0 && run_seed == 0) {
                double da = dist3(wires[a].start, wires[a].end);
                double db = dist3(wires[b].start, wires[b].end);
                if (fabs(da - db) > 1.0) return da < db;
            }
            if (run_seed > 0) {
                return rand_tie[a] < rand_tie[b];
            }
            size_t la = min(wires[a].leads[0].size(), wires[a].leads[1].size());
            size_t lb = min(wires[b].leads[0].size(), wires[b].leads[1].size());
            return la < lb;
        });

        // Helper: enumerate simple duct chains (len <= 5) from start leads' ducts to end leads' ducts
        auto duct_itineraries = [&](int wid) -> vector<vector<int>> {
            const Wire& w = wires[wid];
            if (!w.duct_path.empty()) return {w.duct_path};
            int nd = (int)ducts.size();
            vector<uint8_t> sd(nd, 0), ed(nd, 0);
            for (const auto& L : w.leads[0]) if (w.allowed_mask.empty() || w.allowed_mask[L.duct_id]) sd[L.duct_id] = 1;
            for (const auto& L : w.leads[1]) if (w.allowed_mask.empty() || w.allowed_mask[L.duct_id]) ed[L.duct_id] = 1;
            // Adjacency between perpendicular intersecting ducts
            vector<vector<int>> adj(nd);
            for (int i = 0; i < nd; ++i) {
                if (!w.allowed_mask.empty() && !w.allowed_mask[i]) continue;
                for (int j = 0; j < nd; ++j) {
                    if (i == j || ducts[i].axis == ducts[j].axis) continue;
                    if (!w.allowed_mask.empty() && !w.allowed_mask[j]) continue;
                    if (ducts[i].start - 12.5 <= ducts[j].center && ducts[j].center <= ducts[i].end + 12.5 &&
                        ducts[j].start - 12.5 <= ducts[i].center && ducts[i].center <= ducts[j].end + 12.5) {
                        adj[i].push_back(j);
                    }
                }
            }
            vector<pair<double, vector<int>>> chains;
            vector<int> path;
            vector<uint8_t> used(nd, 0);
            auto dfs = [&](auto&& self, int u, double len_est) -> void {
                if (ed[u]) {
                    const Duct& du = ducts[u];
                    double tail_d = fabs(w.end[du.axis] - (path.size() >= 2 ? ducts[path[path.size() - 2]].center : w.start[du.axis]));
                    chains.push_back({len_est + tail_d, path});
                }
                if (path.size() >= 5) return;
                for (int v : adj[u]) {
                    if (used[v]) continue;
                    double prev_u = path.size() >= 2 ? ducts[path[path.size() - 2]].center : w.start[ducts[u].axis];
                    double seg_d = fabs(ducts[v].center - prev_u);
                    used[v] = 1;
                    path.push_back(v);
                    self(self, v, len_est + seg_d + 25.0);
                    path.pop_back();
                    used[v] = 0;
                }
            };
            for (int i = 0; i < nd; ++i) {
                if (!sd[i]) continue;
                used[i] = 1;
                path.push_back(i);
                dfs(dfs, i, 0.0);
                path.pop_back();
                used[i] = 0;
            }
            sort(chains.begin(), chains.end());
            vector<vector<int>> res;
            for (const auto& [_, ch] : chains) {
                if (res.size() >= 4) break;
                res.push_back(ch);
            }
            return res;
        };

        // Helper: re-allocate a bumped unrouted wire's preferred lead in reserved_lead_grid
        auto refresh_bumped_reservations = [&](const RouteSolution& sol, int installed_wid) {
            if (!sol.valid) return;
            vector<int> bumped;
            reserved_lead_grid.colliding_wires(sol.chords, wires[installed_wid].radius, installed_wid, bumped);
            for (int u : bumped) {
                if (current[u].valid) {
                    reserved_lead_grid.remove_wire(u);
                    continue;
                }
                reserved_lead_grid.remove_wire(u);
                const Wire& uw = wires[u];
                for (int side = 0; side < 2; ++side) {
                    // Keep old pref_lead if it doesn't collide with wire_grid; otherwise find a new clear one
                    int cur_li = pref_lead[u][side];
                    bool keep = false;
                    if (cur_li >= 0 && cur_li < (int)uw.leads[side].size()) {
                        const auto& rch = uw.leads[side][cur_li].reserve_chords.empty()
                                              ? uw.leads[side][cur_li].ext_prefix_chords
                                              : uw.leads[side][cur_li].reserve_chords;
                        if (!wire_grid.hits_any(rch, uw.radius, u)) keep = true;
                    }
                    if (!keep) {
                        int new_li = -1;
                        for (int li = 0; li < (int)uw.leads[side].size(); ++li) {
                            const Lead& L = uw.leads[side][li];
                            if (stem_grid.hits_any(L.chords, uw.radius, u)) continue;
                            const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                            if (!wire_grid.hits_any(rch, uw.radius, u) &&
                                !reserved_lead_grid.hits_any(rch, uw.radius, u)) {
                                new_li = li;
                                break;
                            }
                        }
                        pref_lead[u][side] = new_li;
                    }
                    if (pref_lead[u][side] >= 0) {
                        const Lead& L = uw.leads[side][pref_lead[u][side]];
                        const auto& rch = L.reserve_chords.empty() ? L.ext_prefix_chords : L.reserve_chords;
                        reserved_lead_grid.add_chords(u, rch, uw.radius);
                    }
                }
            }
        };

        // Helper: try hard-clear on coarse, optional alternate duct itineraries (e.g. D_R when D_L is full), then fine
        auto route_hard = [&](int wid, bool allow_fine, int res_mode, bool try_alt_chains,
                              int coarse_exp = 10000, int fine_exp = 18000,
                              bool try_fine_chains = true) -> RouteSolution {
            auto sol = route_wire(wid, true, 0.0, 0.0, false, coarse_exp, 99, 99, 1e9, 1e9, 1.0, res_mode);
            if (sol.valid) return sol;
            auto orig_dp = wires[wid].duct_path;
            auto orig_mask = wires[wid].allowed_mask;
            vector<vector<int>> chains;
            if (try_alt_chains) {
                chains = duct_itineraries(wid);
                for (const auto& ch : chains) {
                    if (ch.size() <= 1) continue;
                    wires[wid].duct_path = ch;
                    wires[wid].allowed_mask.assign(ducts.size(), 0);
                    for (int d : ch) wires[wid].allowed_mask[d] = 1;
                    sol = route_wire(wid, true, 0.0, 0.0, false, 6000, 99, 99, 1e9, 1e9, 1.0, res_mode);
                    if (sol.valid) {
                        wires[wid].duct_path = orig_dp;
                        wires[wid].allowed_mask = orig_mask;
                        return sol;
                    }
                }
                wires[wid].duct_path = orig_dp;
                wires[wid].allowed_mask = orig_mask;
            }
            if (!allow_fine) return sol;
            sol = route_wire(wid, true, 0.0, 0.0, true, fine_exp, 99, 99, 1e9, 1e9, 1.0, res_mode);
            if (sol.valid) return sol;
            if (try_alt_chains && try_fine_chains) {
                for (size_t ci = 0; ci < min<size_t>(chains.size(), 2); ++ci) {
                    const auto& ch = chains[ci];
                    if (ch.size() <= 1) continue;
                    wires[wid].duct_path = ch;
                    wires[wid].allowed_mask.assign(ducts.size(), 0);
                    for (int d : ch) wires[wid].allowed_mask[d] = 1;
                    sol = route_wire(wid, true, 0.0, 0.0, true, 9000, 99, 99, 1e9, 1e9, 1.0, res_mode);
                    if (sol.valid) {
                        wires[wid].duct_path = orig_dp;
                        wires[wid].allowed_mask = orig_mask;
                        return sol;
                    }
                }
                wires[wid].duct_path = orig_dp;
                wires[wid].allowed_mask = orig_mask;
            }
            return sol;
        };

        // Pass 1: Pure Zero-Overlap Incremental Routing respecting front/side pin reservations!
        int routed = warm_count;
        vector<int> unrouted;
        for (int wid : order) {
            if (current[wid].valid) continue;
            // Strict on the ~13 front/side exterior prefixes (NEVER touches duct interior!)
            auto sol = route_hard(wid, true, 2, true, 14000, 22000);
            if (!sol.valid) {
                sol = route_hard(wid, true, 0, true, 12000, 20000);
            }
            if (sol.valid) {
                install_wire(wid, sol);
                refresh_bumped_reservations(sol, wid);
                ++routed;
            } else {
                unrouted.push_back(wid);
            }
        }
        cerr << "Pass 1 (pure zero-overlap): routed=" << routed << "/" << n
             << " in " << fixed << setprecision(2)
             << chrono::duration<double>(chrono::steady_clock::now() - t_start).count()
             << "s | missing=" << unrouted.size() << "\n";
        if (!unrouted.empty()) {
            cerr << "  Missing after Pass 1:";
            for (int wid : unrouted) cerr << " " << wires[wid].name;
            cerr << "\n";
        }

        // Snapshot of best legal (0-overlap) solution seen so far
        auto best_snapshot = current;
        int best_count = routed;
        auto save_best = [&]() {
            int cnt = 0;
            for (int i = 0; i < n; ++i) if (current[i].valid) ++cnt;
            if (cnt > best_count) {
                best_count = cnt;
                best_snapshot = current;
            }
        };

        // Pass 2: History + Tabu Anti-Ping-Pong Zero-Overlap Atomic RRR (multi-hop augmenting chains!)
        vector<int> rip_count(n, 0);
        vector<int> fail_count(n, 0);
        vector<int> last_installed_step(n, -100);
        int max_rrr_steps = 160;
        int stale_steps = 0;
        double time_cap = solve_time_cap;
        for (int step = 0; step < max_rrr_steps && !unrouted.empty(); ++step) {
            if (chrono::duration<double>(chrono::steady_clock::now() - t_start).count() > time_cap) {
                cerr << "Pass 2 time cap reached at step " << step << "\n";
                break;
            }
            int prev_best = best_count;
            // Local Neighborhood Ruin-and-Recreate (LNS) when <= 3 wires remain and RRR stalled:
            // Rip up nearby ordinary neighbors from BOTH ends of wid (up to 2 near start + 2 near end)
            // so neither connector cluster is starved, install wid FIRST, and re-pack the neighborhood!
            int lns_period = (unrouted.size() <= 2) ? 3 : 6;
            if (unrouted.size() <= 3 && stale_steps >= lns_period && stale_steps % lns_period == 0) {
                int lns_idx = (stale_steps / lns_period + run_seed) % (int)unrouted.size();
                int lwid = unrouted[lns_idx];
                const Wire& lw = wires[lwid];
                vector<pair<double, int>> near_s, near_e;
                for (int o = 0; o < n; ++o) {
                    if (o == lwid || !current[o].valid) continue;
                    if (wires[o].fitting.has_fitting && !lw.fitting.has_fitting) continue;
                    double ds = min(dist3(lw.start, wires[o].start), dist3(lw.start, wires[o].end));
                    double de = min(dist3(lw.end, wires[o].start), dist3(lw.end, wires[o].end));
                    double jit = (run_seed > 0 ? (rng() % 100) * 0.12 : 0.0);
                    if (ds <= 40.0) near_s.push_back({ds + jit, o});
                    if (de <= 40.0) near_e.push_back({de + jit, o});
                }
                sort(near_s.begin(), near_s.end());
                sort(near_e.begin(), near_e.end());
                vector<int> rip_nb;
                auto add_nb = [&](int o) {
                    if (find(rip_nb.begin(), rip_nb.end(), o) == rip_nb.end()) rip_nb.push_back(o);
                };
                // Take up to 2 nearest from end AND 2 nearest from start (balanced across both connectors!)
                for (size_t i = 0; i < min<size_t>(near_e.size(), 2); ++i) add_nb(near_e[i].second);
                for (size_t i = 0; i < min<size_t>(near_s.size(), 2); ++i) add_nb(near_s[i].second);
                for (size_t i = 2; i < near_e.size() && rip_nb.size() < 5; ++i) add_nb(near_e[i].second);
                for (size_t i = 2; i < near_s.size() && rip_nb.size() < 5; ++i) add_nb(near_s[i].second);
                if (!rip_nb.empty()) {
                    vector<RouteSolution> saved_nb;
                    for (int nb : rip_nb) { saved_nb.push_back(current[nb]); uninstall_wire(nb); }
                    auto lw_sol = route_hard(lwid, true, 0, true, 12000, 20000, false);
                    if (lw_sol.valid) {
                        install_wire(lwid, lw_sol);
                        vector<int> perm_nb = rip_nb;
                        vector<int> best_nb_fail = rip_nb;
                        vector<RouteSolution> best_nb_sols(rip_nb.size());
                        for (int pi = 0; pi < 2; ++pi) {
                            vector<int> inst_nb, fail_nb;
                            for (int nb : perm_nb) {
                                auto ns = route_hard(nb, true, 0, true, 10000, 16000, false);
                                if (ns.valid) { install_wire(nb, ns); inst_nb.push_back(nb); }
                                else { fail_nb.push_back(nb); if (fail_nb.size() >= 2 && fail_nb.size() >= best_nb_fail.size()) break; }
                            }
                            if (fail_nb.size() < best_nb_fail.size()) {
                                best_nb_fail = fail_nb;
                                for (size_t bi = 0; bi < rip_nb.size(); ++bi) best_nb_sols[bi] = current[rip_nb[bi]];
                            }
                            if (best_nb_fail.empty()) break;
                            for (int nb : inst_nb) uninstall_wire(nb);
                            reverse(perm_nb.begin(), perm_nb.end());
                        }
                        if (best_nb_fail.empty()) {
                            last_installed_step[lwid] = step;
                            unrouted.erase(unrouted.begin() + lns_idx);
                            save_best();
                            stale_steps = 0;
                            cerr << "  RRR step " << step << ": LNS +" << lw.name
                                 << " (repacked " << rip_nb.size() << " neighbors) -> " << best_count << "/" << n << "\n";
                            continue;
                        } else if (best_nb_fail.size() == 1 &&
                                   (!wires[best_nb_fail[0]].fitting.has_fitting || lw.fitting.has_fitting)) {
                            for (size_t bi = 0; bi < rip_nb.size(); ++bi)
                                if (best_nb_sols[bi].valid) install_wire(rip_nb[bi], best_nb_sols[bi]);
                            int kicked = best_nb_fail[0];
                            last_installed_step[lwid] = step;
                            fail_count[kicked] = 0;
                            unrouted.erase(unrouted.begin() + lns_idx);
                            unrouted.push_back(kicked);
                            save_best();
                            ++stale_steps;
                            cerr << "  RRR step " << step << ": LNS-SWAP +" << lw.name
                                 << " -" << wires[kicked].name << " (total=" << best_count << "/" << n << ")\n";
                            continue;
                        } else {
                            uninstall_wire(lwid);
                            for (size_t bi = 0; bi < rip_nb.size(); ++bi) install_wire(rip_nb[bi], saved_nb[bi]);
                        }
                    } else {
                        for (size_t bi = 0; bi < rip_nb.size(); ++bi) install_wire(rip_nb[bi], saved_nb[bi]);
                    }
                }
            }
            int pick_idx = 0;
            if (run_seed == 0 || unrouted.size() == 1) {
                for (int i = 1; i < (int)unrouted.size(); ++i) {
                    int a = unrouted[i], b = unrouted[pick_idx];
                    if (fail_count[a] < fail_count[b] ||
                        (fail_count[a] == fail_count[b] &&
                         make_pair(wires[a].fitting.has_fitting, wires[a].diameter) >
                         make_pair(wires[b].fitting.has_fitting, wires[b].diameter))) {
                        pick_idx = i;
                    }
                }
            } else {
                int min_fc = fail_count[unrouted[0]];
                for (int u : unrouted) min_fc = min(min_fc, fail_count[u]);
                vector<int> pool_idx;
                for (int i = 0; i < (int)unrouted.size(); ++i) {
                    if (fail_count[unrouted[i]] <= min_fc + 1) pool_idx.push_back(i);
                }
                pick_idx = pool_idx[rng() % pool_idx.size()];
            }
            int wid = unrouted[pick_idx];
            ++fail_count[wid];
            bool allow_fine_step = (fail_count[wid] >= 2 || unrouted.size() <= 5);

            // Fast direct hard-clear check (coarse first; full alt-chains + fine when <= 4 unrouted)
            auto direct_sol = route_hard(wid, allow_fine_step && unrouted.size() <= 4, 0, unrouted.size() <= 4, 12000, 22000);
            if (direct_sol.valid) {
                install_wire(wid, direct_sol);
                last_installed_step[wid] = step;
                unrouted.erase(unrouted.begin() + pick_idx);
                save_best();
                cerr << "  RRR step " << step << ": direct " << wires[wid].name
                     << " (" << best_count << "/" << n << ")\n";
                continue;
            }

            // Tabu penalty on recently installed wires forces multi-hop augmenting chains (NO ping-pong!)
            // Strongly protect fitted wires (splice sleeves) from being disturbed by ordinary wires.
            // Add slight per-seed jitter so parallel workers explore distinct augmenting paths!
            for (int i = 0; i < n; ++i) {
                double tabu = (step - last_installed_step[i] <= 6) ? 14.0 : 0.0;
                double fit_w = wires[i].fitting.has_fitting ? 5.0 : 1.0;
                double jitter = (run_seed > 0) ? ((rng() % 100) * 0.004) : 0.0;
                wire_weights[i] = fit_w + 0.65 * rip_count[i] + tabu + jitter;
            }

            // Minimum-blocker soft route for wid
            bool use_fine = (fail_count[wid] % 2 == 0 && allow_fine_step);
            double pw = (run_seed > 0) ? (280.0 + (rng() % 420)) : (380.0 + 140.0 * (step % 5));
            double hw = 16.0 + 3.0 * step;
            auto soft = route_wire(wid, false, pw, hw, use_fine, use_fine ? 26000 : 16000);
            if (!soft.valid && !use_fine) {
                use_fine = true;
                soft = route_wire(wid, false, pw, hw, true, 30000);
            }
            if (!soft.valid) continue;

            vector<int> blockers;
            wire_grid.colliding_wires(soft.chords, wires[wid].radius, wid, blockers);
            if (wires[wid].fitting.has_fitting && soft.fitting.valid) {
                vector<int> fhits;
                vector<Chord> fc = {soft.fitting.chord};
                wire_grid.colliding_wires(fc, soft.fitting.radius + 0.002, wid, fhits);
                for (int h : fhits)
                    if (find(blockers.begin(), blockers.end(), h) == blockers.end())
                        blockers.push_back(h);
            }
            if (blockers.empty()) {
                install_wire(wid, soft);
                last_installed_step[wid] = step;
                unrouted.erase(unrouted.begin() + pick_idx);
                save_best();
                cerr << "  RRR step " << step << ": soft-clear " << wires[wid].name
                     << " (" << best_count << "/" << n << ")\n";
                continue;
            }
            size_t max_blockers = (unrouted.size() <= 3) ? 8 : 6;
            if (blockers.size() > max_blockers) {
                for (const auto& ch : soft.chords) hist_grid.bump_chord(ch, 5.0f);
                continue;
            }

            for (const auto& ch : soft.chords) {
                if (wire_grid.hits_chord(ch, wires[wid].radius, wid)) {
                    hist_grid.bump_chord(ch, 6.0f);
                }
            }
            if (wires[wid].fitting.has_fitting && soft.fitting.valid) {
                hist_grid.bump_chord(soft.fitting.chord, 10.0f);
            }

            vector<RouteSolution> saved_b;
            saved_b.reserve(blockers.size());
            for (int b : blockers) {
                saved_b.push_back(current[b]);
                uninstall_wire(b);
            }

            // Try fresh clean hard route for wid first; reuse soft directly if fresh fails
            auto w_hard = route_wire(wid, true, 0.0, 0.0, false, 12000);
            if (!w_hard.valid && !wire_grid.hits_any(soft.chords, wires[wid].radius, wid)) {
                if (!wires[wid].fitting.has_fitting) {
                    w_hard = soft;
                } else {
                    double fp = 0.0;
                    auto fit = place_inline_fitting(wires[wid], soft.points, ducts, boxes, fixed_grid, wire_grid, hist_grid, true, 0.0, 0.0, fp);
                    if (fit.valid) { soft.fitting = fit; w_hard = soft; }
                }
            }
            if (!w_hard.valid && allow_fine_step) {
                w_hard = route_hard(wid, true, 0, true, 14000, 24000);
            }

            if (!w_hard.valid) {
                for (size_t i = 0; i < blockers.size(); ++i) install_wire(blockers[i], saved_b[i]);
                continue;
            }

            install_wire(wid, w_hard);

            // Restore ALL blockers with coarse duct-itinerary capability (fast: no fine alt-chains!)
            vector<int> perm = blockers;
            sort(perm.begin(), perm.end(), [&](int a, int b) {
                return make_pair(wires[a].fitting.has_fitting, wires[a].diameter) >
                       make_pair(wires[b].fitting.has_fitting, wires[b].diameter);
            });
            vector<int> best_failed = blockers;
            vector<RouteSolution> best_restored_sols(blockers.size());
            int max_perms = blockers.size() <= 1 ? 1 : 2;
            bool b_alt = (blockers.size() <= 4 || unrouted.size() <= 4);
            for (int p_i = 0; p_i < max_perms; ++p_i) {
                vector<int> installed_b, failed_b;
                for (int b : perm) {
                    auto b_sol = route_hard(b, allow_fine_step, 0, b_alt, 10000, 16000, false);
                    if (b_sol.valid) {
                        install_wire(b, b_sol);
                        installed_b.push_back(b);
                    } else {
                        failed_b.push_back(b);
                        if (failed_b.size() >= 2 && failed_b.size() >= best_failed.size()) break;
                    }
                }
                if (failed_b.size() < best_failed.size()) {
                    best_failed = failed_b;
                    for (size_t bi = 0; bi < blockers.size(); ++bi) {
                        best_restored_sols[bi] = current[blockers[bi]];
                    }
                }
                if (best_failed.empty()) break;
                for (int b : installed_b) uninstall_wire(b);
                if (!failed_b.empty()) {
                    auto it = find(perm.begin(), perm.end(), failed_b[0]);
                    if (it != perm.end() && it != perm.begin()) {
                        rotate(perm.begin(), it, it + 1);
                    } else {
                        rotate(perm.begin(), perm.begin() + 1, perm.end());
                    }
                }
            }

            // 2-Hop Atomic Augmenting Path when <= 3 wires remain and exactly 1 blocker failed!
            // Try routing that 1 failed blocker `fb` softly, displacing 1-2 sub-blockers `sub_b`,
            // and restoring `sub_b` hard-clear -> closes 2-hop deadlocks in ONE atomic step!
            if (best_failed.size() == 1 && unrouted.size() <= 3) {
                for (size_t bi = 0; bi < blockers.size(); ++bi) {
                    if (best_restored_sols[bi].valid) install_wire(blockers[bi], best_restored_sols[bi]);
                }
                int fb = best_failed[0];
                // Protect wid + already-restored blockers from being hit by fb's 2nd hop
                double old_w_wid = wire_weights[wid];
                wire_weights[wid] = 100.0;
                vector<double> old_w_b(blockers.size());
                for (size_t bi = 0; bi < blockers.size(); ++bi) {
                    old_w_b[bi] = wire_weights[blockers[bi]];
                    wire_weights[blockers[bi]] = 100.0;
                }
                auto fb_soft = route_wire(fb, false, 320.0, hw, false, 10000);
                if (!fb_soft.valid) fb_soft = route_wire(fb, false, 320.0, hw, true, 14000);
                wire_weights[wid] = old_w_wid;
                for (size_t bi = 0; bi < blockers.size(); ++bi) wire_weights[blockers[bi]] = old_w_b[bi];

                if (fb_soft.valid) {
                    vector<int> sub_b;
                    wire_grid.colliding_wires(fb_soft.chords, wires[fb].radius, fb, sub_b);
                    if (wires[fb].fitting.has_fitting && fb_soft.fitting.valid) {
                        vector<int> fh;
                        vector<Chord> fc = {fb_soft.fitting.chord};
                        wire_grid.colliding_wires(fc, fb_soft.fitting.radius + 0.002, fb, fh);
                        for (int h : fh) if (find(sub_b.begin(), sub_b.end(), h) == sub_b.end()) sub_b.push_back(h);
                    }
                    bool sub_disjoint = !sub_b.empty() && sub_b.size() <= 3;
                    for (int sb : sub_b) {
                        if (sb == wid || find(blockers.begin(), blockers.end(), sb) != blockers.end()) {
                            sub_disjoint = false;
                            break;
                        }
                    }
                    if (sub_disjoint) {
                        vector<RouteSolution> saved_sub;
                        for (int sb : sub_b) {
                            saved_sub.push_back(current[sb]);
                            uninstall_wire(sb);
                        }
                        bool fb_ok = !wire_grid.hits_any(fb_soft.chords, wires[fb].radius, fb);
                        if (fb_ok && wires[fb].fitting.has_fitting) {
                            double fp2 = 0.0;
                            auto f2 = place_inline_fitting(wires[fb], fb_soft.points, ducts, boxes, fixed_grid, wire_grid, hist_grid, true, 0.0, 0.0, fp2);
                            if (f2.valid) fb_soft.fitting = f2;
                            else fb_ok = false;
                        }
                        if (fb_ok) {
                            install_wire(fb, fb_soft);
                            bool all_sub_ok = true;
                            vector<int> inst_sub;
                            for (int sb : sub_b) {
                                auto sb_sol = route_hard(sb, true, 0, true, 10000, 16000, false);
                                if (sb_sol.valid) {
                                    install_wire(sb, sb_sol);
                                    inst_sub.push_back(sb);
                                } else {
                                    all_sub_ok = false;
                                    break;
                                }
                            }
                            if (all_sub_ok) {
                                best_failed.clear();
                                for (int sb : sub_b) ++rip_count[sb];
                                cerr << "  RRR step " << step << ": 2-HOP AUGMENT +" << wires[wid].name
                                     << " via " << wires[fb].name << " (sub=" << sub_b.size() << ")\n";
                            } else {
                                for (int sb : inst_sub) uninstall_wire(sb);
                                uninstall_wire(fb);
                                for (size_t si = 0; si < sub_b.size(); ++si) install_wire(sub_b[si], saved_sub[si]);
                            }
                        } else {
                            for (size_t si = 0; si < sub_b.size(); ++si) install_wire(sub_b[si], saved_sub[si]);
                        }
                    }
                }
                if (!best_failed.empty()) {
                    // Undo temporary blocker reinstall before normal SWAP/revert branch below
                    for (size_t bi = 0; bi < blockers.size(); ++bi) {
                        if (best_restored_sols[bi].valid) uninstall_wire(blockers[bi]);
                    }
                }
            }

            if (best_failed.empty()) {
                for (int b : blockers) ++rip_count[b];
                last_installed_step[wid] = step;
                unrouted.erase(unrouted.begin() + pick_idx);
                save_best();
                stale_steps = 0;
                cerr << "  RRR step " << step << ": ATOMIC +" << wires[wid].name
                     << " (moved " << blockers.size() << ") -> " << best_count << "/" << n << "\n";
            } else if (best_failed.size() == 1 &&
                       (step - last_installed_step[best_failed[0]] > 3 || fail_count[wid] >= 3) &&
                       (!wires[best_failed[0]].fitting.has_fitting || wires[wid].fitting.has_fitting)) {
                for (size_t bi = 0; bi < blockers.size(); ++bi) {
                    if (best_restored_sols[bi].valid) install_wire(blockers[bi], best_restored_sols[bi]);
                }
                int kicked = best_failed[0];
                ++rip_count[kicked];
                last_installed_step[wid] = step;
                fail_count[kicked] = 0; // Give the newly kicked wire immediate turn to complete augmenting chain!
                unrouted.erase(unrouted.begin() + pick_idx);
                unrouted.push_back(kicked);
                save_best();
                stale_steps = (best_count > prev_best) ? 0 : (stale_steps + 1);
                cerr << "  RRR step " << step << ": SWAP +" << wires[wid].name
                     << " -" << wires[kicked].name << " (total=" << best_count << "/" << n << ")\n";
            } else {
                uninstall_wire(wid);
                for (size_t i = 0; i < blockers.size(); ++i) install_wire(blockers[i], saved_b[i]);
                for (int b : blockers) ++rip_count[b];
                ++stale_steps;
            }
        }

        // Restore best_snapshot if a late swap reduced count
        int cur_cnt = 0;
        for (int i = 0; i < n; ++i) if (current[i].valid) ++cur_cnt;
        if (cur_cnt < best_count) {
            for (int i = 0; i < n; ++i) install_wire(i, best_snapshot[i]);
        }

        // Phase 3: Zero-Collision Front-Panel & Path-Length Polish
        // Also polish warm-started front-facing wires by estimating current outside_x from points
        auto estimate_front_ox = [&](int wid, int side) -> double {
            const auto& pts = current[wid].points;
            if (pts.size() < 2) return 0.0;
            const Wire& w = wires[wid];
            const Vec3& dir = side == 0 ? w.start_dir : w.end_dir;
            if (dir.z < 0.9) return 0.0;
            double ox = 0.0;
            int n_p = (int)pts.size();
            for (int k = 0; k + 1 < n_p; ++k) {
                const Vec3& a = side == 0 ? pts[k] : pts[n_p - 1 - k];
                const Vec3& b = side == 0 ? pts[k + 1] : pts[n_p - 2 - k];
                bool in_d = false;
                for (const auto& d : ducts) {
                    double t0, t1;
                    if (clip_box(a, b, d.box, t0, t1) && t1 - t0 > 1e-8) {
                        ox += fabs(b.x - a.x) * t0;
                        in_d = true;
                        break;
                    }
                }
                if (in_d) break;
                ox += fabs(b.x - a.x);
            }
            return ox;
        };

        int improved_leads = 0, shortened = 0;
        for (int wid = 0; wid < n; ++wid) {
            if (!current[wid].valid) continue;
            int sli = current[wid].start_lead_idx, eli = current[wid].end_lead_idx;
            bool is_front = (wires[wid].start_dir.z > 0.9 || wires[wid].end_dir.z > 0.9);
            if ((sli < 0 || eli < 0) && !is_front) continue;
            double ox0 = (sli >= 0) ? wires[wid].leads[0][sli].outside_x : estimate_front_ox(wid, 0);
            double ox1 = (eli >= 0) ? wires[wid].leads[1][eli].outside_x : estimate_front_ox(wid, 1);
            int t0 = (sli >= 0) ? wires[wid].leads[0][sli].tier : 2;
            int t1 = (eli >= 0) ? wires[wid].leads[1][eli].tier : 2;
            int sk0 = (sli >= 0) ? wires[wid].leads[0][sli].skipped : 0;
            int sk1 = (eli >= 0) ? wires[wid].leads[1][eli].skipped : 0;
            bool can_tighten = (t0 > 0 || t1 > 0 || sk0 > 0 || sk1 > 0 || ox0 > 8.0 || ox1 > 8.0);
            if (!can_tighten) continue;
            RouteSolution old_sol = current[wid];
            double old_lead_cost = (sli >= 0 && eli >= 0)
                ? (wires[wid].leads[0][sli].base_cost + wires[wid].leads[1][eli].base_cost)
                : (18.0 * (ox0 + ox1) + 220.0 * (t0 + t1));
            uninstall_wire(wid);
            RouteSolution better = route_wire(
                wid, true, 0.0, 0.0, false, 25000,
                t0, t1, max(ox0 - 0.5, 0.0) + (wires[wid].start_dir.z > 0.9 ? 0.0 : 1e6),
                max(ox1 - 0.5, 0.0) + (wires[wid].end_dir.z > 0.9 ? 0.0 : 1e6), 5.0);
            if (better.valid) {
                const Lead& nsl = wires[wid].leads[0][better.start_lead_idx];
                const Lead& nel = wires[wid].leads[1][better.end_lead_idx];
                double new_lead_cost = nsl.base_cost + nel.base_cost;
                bool front_improved = (wires[wid].start_dir.z > 0.9 && nsl.outside_x < ox0 - 0.2) ||
                                      (wires[wid].end_dir.z > 0.9 && nel.outside_x < ox1 - 0.2);
                if (front_improved || new_lead_cost < old_lead_cost - 1.0 ||
                    (fabs(new_lead_cost - old_lead_cost) <= 1.0 && better.length < old_sol.length - 2.0)) {
                    install_wire(wid, better);
                    ++improved_leads;
                    continue;
                }
            }
            install_wire(wid, old_sol);
        }

        // Shorten any long detours without degrading lead quality
        for (int wid = 0; wid < n; ++wid) {
            if (!current[wid].valid) continue;
            int sli = current[wid].start_lead_idx, eli = current[wid].end_lead_idx;
            if (sli < 0 || eli < 0) continue;
            double manhattan = fabs(wires[wid].start.x - wires[wid].end.x) +
                               fabs(wires[wid].start.y - wires[wid].end.y) +
                               fabs(wires[wid].start.z - wires[wid].end.z);
            if (current[wid].length < manhattan * 1.45 + 80.0) continue;
            const Lead& sl = wires[wid].leads[0][sli];
            const Lead& el = wires[wid].leads[1][eli];
            RouteSolution old_sol = current[wid];
            uninstall_wire(wid);
            RouteSolution better = route_wire(
                wid, true, 0.0, 0.0, false, 25000,
                sl.tier, el.tier, sl.outside_x + 0.05, el.outside_x + 0.05, 2.0);
            if (better.valid && better.length < old_sol.length - 10.0) {
                install_wire(wid, better);
                ++shortened;
            } else {
                install_wire(wid, old_sol);
            }
        }

        // Phase 3b: Eliminate any residual in-duct hairpin U-turns (axial backtrack > 24 mm)
        constexpr double BT_LIMIT = 24.0;
        int unwound = 0;
        for (int pass = 0; pass < 3; ++pass) {
            for (int wid = 0; wid < n; ++wid) {
                if (!current[wid].valid) continue;
                double old_bt = max_duct_backtrack(current[wid].points);
                if (old_bt <= BT_LIMIT) continue;
                RouteSolution old_sol = current[wid];
                uninstall_wire(wid);
                RouteSolution clean = route_wire(wid, true, 0.0, 0.0, false, 25000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                if (!clean.valid || max_duct_backtrack(clean.points) > BT_LIMIT) {
                    auto clean_f = route_wire(wid, true, 0.0, 0.0, true, 30000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                    if (clean_f.valid && (!clean.valid || max_duct_backtrack(clean_f.points) < max_duct_backtrack(clean.points))) {
                        clean = std::move(clean_f);
                    }
                }
                if (clean.valid && max_duct_backtrack(clean.points) < old_bt - 5.0 &&
                    clean.length <= old_sol.length + 250.0) {
                    install_wire(wid, clean);
                    ++unwound;
                    continue;
                }
                // Atomic 1..6-blocker unwind: find a strict no-uturn soft route and relocate its blockers monotonically.
                auto soft_nu = route_wire(wid, false, 200.0, 0.0, false, 20000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                if (!soft_nu.valid || max_duct_backtrack(soft_nu.points) > BT_LIMIT) {
                    auto soft_f = route_wire(wid, false, 200.0, 0.0, true, 25000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                    if (soft_f.valid && max_duct_backtrack(soft_f.points) <= BT_LIMIT) soft_nu = std::move(soft_f);
                }
                if (soft_nu.valid && max_duct_backtrack(soft_nu.points) <= BT_LIMIT &&
                    soft_nu.length <= old_sol.length + 250.0) {
                    vector<int> b_hits;
                    wire_grid.colliding_wires(soft_nu.chords, wires[wid].radius, wid, b_hits);
                    if (wires[wid].fitting.has_fitting && soft_nu.fitting.valid) {
                        vector<int> fh;
                        vector<Chord> fc = {soft_nu.fitting.chord};
                        wire_grid.colliding_wires(fc, soft_nu.fitting.radius + 0.002, wid, fh);
                        for (int h : fh) if (find(b_hits.begin(), b_hits.end(), h) == b_hits.end()) b_hits.push_back(h);
                    }
                    if (!b_hits.empty() && b_hits.size() <= 6) {
                        vector<RouteSolution> saved_bh;
                        for (int b : b_hits) { saved_bh.push_back(current[b]); uninstall_wire(b); }
                        auto w_nu = route_wire(wid, true, 0.0, 0.0, false, 20000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                        if (!w_nu.valid) w_nu = route_wire(wid, true, 0.0, 0.0, true, 25000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                        bool ok_all = w_nu.valid && max_duct_backtrack(w_nu.points) <= BT_LIMIT &&
                                      w_nu.length <= old_sol.length + 250.0;
                        vector<int> re_b;
                        if (ok_all) {
                            install_wire(wid, w_nu);
                            for (int b : b_hits) {
                                auto bs = route_wire(b, true, 0.0, 0.0, false, 20000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                                if (!bs.valid) bs = route_wire(b, true, 0.0, 0.0, true, 25000, 99, 99, 1e9, 1e9, 1.0, 0, false);
                                if (bs.valid && max_duct_backtrack(bs.points) <= BT_LIMIT) {
                                    install_wire(b, bs);
                                    re_b.push_back(b);
                                } else {
                                    ok_all = false;
                                    break;
                                }
                            }
                        }
                        if (ok_all) {
                            ++unwound;
                            continue;
                        }
                        for (int b : re_b) uninstall_wire(b);
                        uninstall_wire(wid);
                        for (size_t i = 0; i < b_hits.size(); ++i) install_wire(b_hits[i], saved_bh[i]);
                    }
                }
                install_wire(wid, old_sol);
            }
        }

        auto t_end = chrono::steady_clock::now();
        int final_routed = 0;
        for (int i = 0; i < n; ++i) if (current[i].valid) ++final_routed;
        auto final_conf = find_all_conflicts();
        cerr << "C++ PathFinder done in " << fixed << setprecision(2)
             << chrono::duration<double>(t_end - t_start).count()
             << "s | routed=" << final_routed << "/" << n
             << " conflicts=" << final_conf.size()
             << " polished=" << improved_leads << " shortened=" << shortened
             << " unwound=" << unwound << "\n";
    }
};

int main(int argc, char** argv) {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);
    if (argc < 3 || argc > 5) {
        cerr << "Usage: duct_pathfinder <input.txt> <output.txt> [seed] [time_cap_s]\n";
        return 2;
    }
    ifstream in(argv[1]);
    if (!in) {
        cerr << "Failed to open input: " << argv[1] << "\n";
        return 2;
    }

    Solver solver;
    if (argc >= 4) solver.run_seed = stoi(argv[3]);
    if (argc >= 5) solver.solve_time_cap = stod(argv[4]);
    solver.world = {{INF, INF, INF}, {-INF, -INF, -INF}};
    auto expand_world = [&](const Box& b) {
        for (int k = 0; k < 3; ++k) {
            solver.world.lo[k] = min(solver.world.lo[k], b.lo[k]);
            solver.world.hi[k] = max(solver.world.hi[k], b.hi[k]);
        }
    };

    // 1. Read Ducts
    int n_ducts;
    in >> n_ducts;
    solver.ducts.resize(n_ducts);
    for (int i = 0; i < n_ducts; ++i) {
        Duct& d = solver.ducts[i];
        d.id = i;
        in >> d.name >> d.axis >> d.side >> d.start >> d.end >> d.center >> d.shift
           >> d.pitch >> d.slot_width >> d.side_wall_thickness;
        for (int k = 0; k < 3; ++k) in >> d.box.lo[k];
        for (int k = 0; k < 3; ++k) in >> d.box.hi[k];
        expand_world(d.box);
        int n_slots; in >> n_slots;
        d.slots.resize(n_slots);
        for (int s = 0; s < n_slots; ++s) in >> d.slots[s];
        int n_cuts; in >> n_cuts;
        d.cutouts.resize(n_cuts);
        for (int c = 0; c < n_cuts; ++c) in >> d.cutouts[c].bank >> d.cutouts[c].lo >> d.cutouts[c].hi;
        for (int bi = 0; bi < 2; ++bi) {
            int n_op; in >> n_op;
            d.openings[bi].resize(n_op);
            for (int o = 0; o < n_op; ++o) in >> d.openings[bi][o].first >> d.openings[bi][o].second;
        }
        int n_sol; in >> n_sol;
        d.solids.resize(n_sol);
        for (int s = 0; s < n_sol; ++s) {
            for (int k = 0; k < 3; ++k) in >> d.solids[s].lo[k];
            for (int k = 0; k < 3; ++k) in >> d.solids[s].hi[k];
        }
    }

    // 2. Read Obstacle Boxes
    int n_boxes;
    in >> n_boxes;
    solver.boxes.resize(n_boxes);
    for (int i = 0; i < n_boxes; ++i) {
        in >> solver.boxes[i].name;
        for (int k = 0; k < 3; ++k) in >> solver.boxes[i].box.lo[k];
        for (int k = 0; k < 3; ++k) in >> solver.boxes[i].box.hi[k];
        expand_world(solver.boxes[i].box);
    }

    // 3. Read Fixed Cable Chords
    int n_fixed;
    in >> n_fixed;
    vector<pair<double, vector<Chord>>> fixed_items(n_fixed);
    for (int i = 0; i < n_fixed; ++i) {
        double rad; int n_ch;
        in >> rad >> n_ch;
        fixed_items[i].first = rad;
        fixed_items[i].second.resize(n_ch);
        for (int c = 0; c < n_ch; ++c) {
            Chord& ch = fixed_items[i].second[c];
            in >> ch.a.x >> ch.a.y >> ch.a.z >> ch.b.x >> ch.b.y >> ch.b.z >> ch.err;
            ch.bb = make_bounds(ch.a, ch.b);
            expand_world(ch.bb);
        }
    }

    // 4. Read Wires & Pre-validated Leads
    int n_wires;
    in >> n_wires;
    solver.wires.resize(n_wires);
    for (int i = 0; i < n_wires; ++i) {
        Wire& w = solver.wires[i];
        w.id = i;
        in >> w.name >> w.diameter >> w.fillet >> w.ceiling
           >> w.start.x >> w.start.y >> w.start.z
           >> w.end.x >> w.end.y >> w.end.z
           >> w.start_dir.x >> w.start_dir.y >> w.start_dir.z
           >> w.end_dir.x >> w.end_dir.y >> w.end_dir.z
           >> w.start_stem.x >> w.start_stem.y >> w.start_stem.z
           >> w.end_stem.x >> w.end_stem.y >> w.end_stem.z
           >> w.from_dev >> w.to_dev;
        w.radius = w.diameter * 0.5;
        expand_world(make_bounds(w.start, w.end));
        int n_allow; in >> n_allow;
        w.allowed_ducts.resize(n_allow);
        for (int j = 0; j < n_allow; ++j) in >> w.allowed_ducts[j];
        if (!w.allowed_ducts.empty()) {
            w.allowed_mask.assign(n_ducts, 0);
            for (int d : w.allowed_ducts) if (d >= 0 && d < n_ducts) w.allowed_mask[d] = 1;
        }
        int n_dp; in >> n_dp;
        w.duct_path.resize(n_dp);
        for (int j = 0; j < n_dp; ++j) in >> w.duct_path[j];
        if (!w.duct_path.empty()) {
            w.allowed_mask.assign(n_ducts, 0);
            for (int d : w.duct_path) if (d >= 0 && d < n_ducts) w.allowed_mask[d] = 1;
        }
        int has_fit; in >> has_fit;
        w.fitting.has_fitting = (has_fit != 0);
        if (w.fitting.has_fitting) {
            in >> w.fitting.side >> w.fitting.length >> w.fitting.radius >> w.fitting.reach;
        }
        for (int side = 0; side < 2; ++side) {
            int n_leads; in >> n_leads;
            w.leads[side].reserve(n_leads);
            for (int l = 0; l < n_leads; ++l) {
                Lead L;
                int n_pts;
                in >> L.duct_id >> L.tier >> L.skipped >> L.outside_x >> L.exposed_len >> L.base_cost >> n_pts;
                L.points.resize(n_pts);
                for (int p = 0; p < n_pts; ++p) in >> L.points[p].x >> L.points[p].y >> L.points[p].z;
                if (build_pieces(L.points, w.fillet, L.chords)) {
                    // Exterior prefix: everything before the final inside-duct straight segment
                    if (L.points.size() >= 3) {
                        vector<Vec3> pref(L.points.begin(), L.points.end() - 1);
                        build_pieces(pref, w.fillet, L.ext_prefix_chords);
                    }
                    // Exact untrimmed exterior + comb-entry corridor (stops <= 0.5mm inside duct wall,
                    // guaranteed never trimmed by interior fillet at L.points.back())
                    if (L.duct_id >= 0 && L.duct_id < n_ducts) {
                        const Duct& ld = solver.ducts[L.duct_id];
                        for (size_t ci = 0; ci < L.chords.size(); ++ci) {
                            const Chord& c = L.chords[ci];
                            bool is_last = (ci + 1 == L.chords.size());
                            double t0 = 0.0, t1 = 0.0;
                            if (!clip_box(c.a, c.b, ld.box, t0, t1) || t1 - t0 <= 1e-8) {
                                L.reserve_chords.push_back(c);
                            } else {
                                double slen = dist3(c.a, c.b);
                                double safe_max = is_last ? max(0.0, slen - w.fillet - 0.15) : slen;
                                double want = min(slen, t0 * slen + 0.5);
                                double stop_d = min(want, safe_max);
                                if (c.err == 0.0 && slen > 1e-6 && stop_d > 1e-4) {
                                    Vec3 b_end = along3(c.a, sub3(c.b, c.a), stop_d / slen);
                                    L.reserve_chords.push_back({make_bounds(c.a, b_end), c.a, b_end, 0.0});
                                } else if (t0 > 1e-4) {
                                    L.reserve_chords.push_back(c);
                                }
                                break;
                            }
                        }
                    }
                    if (L.reserve_chords.empty()) L.reserve_chords = L.ext_prefix_chords;
                    w.leads[side].push_back(std::move(L));
                }
            }
        }
    }

    // 5. Optional warm-start routes
    int n_warm = 0;
    if (in >> n_warm && n_warm > 0) {
        solver.initial_routes.assign(n_wires, {});
        for (int wi = 0; wi < n_warm; ++wi) {
            int wid, npts, has_f;
            in >> wid >> npts >> has_f;
            RouteSolution sol;
            sol.points.resize(npts);
            for (int p = 0; p < npts; ++p) in >> sol.points[p].x >> sol.points[p].y >> sol.points[p].z;
            if (has_f) {
                sol.fitting.valid = true;
                in >> sol.fitting.a.x >> sol.fitting.a.y >> sol.fitting.a.z
                   >> sol.fitting.b.x >> sol.fitting.b.y >> sol.fitting.b.z
                   >> sol.fitting.center.x >> sol.fitting.center.y >> sol.fitting.center.z
                   >> sol.fitting.radius;
                sol.fitting.chord = {make_bounds(sol.fitting.a, sol.fitting.b), sol.fitting.a, sol.fitting.b, 0.0};
            } else {
                sol.fitting.valid = !solver.wires[wid].fitting.has_fitting;
            }
            if (wid >= 0 && wid < n_wires && build_pieces(sol.points, solver.wires[wid].fillet, sol.chords)) {
                sol.valid = true;
                sol.length = filleted_length(sol.points, solver.wires[wid].fillet);
                solver.initial_routes[wid] = std::move(sol);
            }
        }
    }

    // Initialize spatial grids
    solver.fixed_grid.init(solver.world, 18.0, max(1, n_fixed));
    for (int i = 0; i < n_fixed; ++i) {
        solver.fixed_grid.add_chords(i, fixed_items[i].second, fixed_items[i].first);
    }
    solver.stem_grid.init(solver.world, 18.0, max(1, n_wires));
    for (int i = 0; i < n_wires; ++i) {
        const auto& w = solver.wires[i];
        vector<Chord> sc;
        if (dist3(w.start, w.start_stem) > 0.05) {
            sc.push_back({make_bounds(w.start, w.start_stem), w.start, w.start_stem, 0.0});
        }
        if (dist3(w.end, w.end_stem) > 0.05) {
            sc.push_back({make_bounds(w.end, w.end_stem), w.end, w.end_stem, 0.0});
        }
        if (!sc.empty()) {
            solver.stem_grid.add_chords(i, sc, w.radius);
        }
    }
    solver.reserved_lead_grid.init(solver.world, 18.0, max(1, n_wires));
    solver.wire_grid.init(solver.world, 18.0, max(1, n_wires));
    solver.hist_grid.init(solver.world, 6.0);

    solver.solve();

    // Write output
    ofstream out(argv[2]);
    out << setprecision(12);
    out << n_wires << "\n";
    for (int i = 0; i < n_wires; ++i) {
        const auto& sol = solver.current[i];
        if (!sol.valid) {
            out << solver.wires[i].name << " 0 0\n";
            continue;
        }
        int has_f = (solver.wires[i].fitting.has_fitting && sol.fitting.valid) ? 1 : 0;
        out << solver.wires[i].name << " " << sol.points.size() << " " << has_f << "\n";
        for (const auto& p : sol.points) {
            out << p.x << " " << p.y << " " << p.z << "\n";
        }
        if (has_f) {
            out << sol.fitting.a.x << " " << sol.fitting.a.y << " " << sol.fitting.a.z << " "
                << sol.fitting.b.x << " " << sol.fitting.b.y << " " << sol.fitting.b.z << " "
                << sol.fitting.center.x << " " << sol.fitting.center.y << " " << sol.fitting.center.z << " "
                << sol.fitting.radius << "\n";
        }
    }
    return 0;
}
