// Select one clearance-checked candidate per circuit. Failed circuits remain explicit.
#include <algorithm>
#include <cstdint>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <vector>
#include <string>
#include <tuple>
#include <utility>
using Vec = std::array<double,3>;
Vec minus3(Vec a,Vec b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
double dot(Vec a,Vec b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
Vec cross(Vec a,Vec b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
struct Chord {Vec a,b,lo,hi; double radius;};
bool collide(const Chord &a,const Chord &b){
    for(int k=0;k<3;k++)if(a.lo[k]>b.hi[k]||b.lo[k]>a.hi[k])return false;
    Vec u=minus3(a.b,a.a),v=minus3(b.b,b.a),w=minus3(a.a,b.a),n=cross(u,v);
    double uu=dot(u,u),vv=dot(v,v),uv=dot(u,v),uw=dot(u,w),vw=dot(v,w),den=dot(n,n);
    double s=den?std::clamp(dot(cross(v,w),n)/den,0.,1.):0.;
    double t=vv?(uv*s+vw)/vv:0.;
    if(!vv||t<0||t>1){t=std::clamp(t,0.,1.);s=uu?std::clamp((uv*t-uw)/uu,0.,1.):0.;}
    for(int k=0;k<3;k++)w[k]+=s*u[k]-t*v[k];
    return dot(w,w)<std::pow(a.radius+b.radius,2);
}
struct Route {std::vector<Chord> chords; int misses=0, row=0; double pin=0,slot=0; double worst=0, lateral=0, length=0;};
int main(int argc,char**argv){
    if(argc!=3 && argc!=4)return 2;
    const bool front = argc==4 && std::string(argv[3])=="--front";
    const bool portfolio = argc==4 && std::string(argv[3])=="--portfolio";
    const bool ranked = front || portfolio || (argc==4 && std::string(argv[3])=="--ranked");
    std::ifstream in(argv[1]); int groups;in>>groups;
    std::vector<std::vector<int>> available(groups);
    std::vector<int> value(groups),order(groups),choice(groups,-1);
    std::vector<Route> routes;
    for(int g=0;g<groups;g++){
        int options;in>>value[g]>>options;
        for(int j=0;j<options;j++){
            available[g].push_back(routes.size());routes.emplace_back();
            auto &route=routes.back();
            if(ranked)in>>route.misses>>route.worst>>route.lateral>>route.length;
            if(front)in>>route.row>>route.pin>>route.slot;
            int count;in>>count;
            for(int i=0;i<count;i++){
                Chord c;in>>c.radius;
                for(double &x:c.a)in>>x;
                for(double &x:c.b)in>>x;
                for(int k=0;k<3;k++){c.lo[k]=std::min(c.a[k],c.b[k])-c.radius;c.hi[k]=std::max(c.a[k],c.b[k])+c.radius;}
                routes.back().chords.push_back(c);
            }
        }
    }
    const int total=routes.size();
    // Two bits per unordered pair. For large jobs use a bounded direct-mapped
    // cache and recompute on eviction rather than allocating quadratic memory.
    const size_t pairs = size_t(total) * (size_t(total) + 1) / 2;
    const size_t cacheSlots = 1u << 21;
    const bool dense = pairs <= 160000000;
    std::vector<uint8_t> table(dense ? (pairs + 3) / 4 : 0);
    std::vector<uint64_t> cache(dense ? 0 : cacheSlots);
    auto incompatible = [&](int a, int b) {
        if (a > b) std::swap(a,b);
        const uint64_t key = uint64_t(b) * (uint64_t(b) + 1) / 2 + a;
        const unsigned shift = 2 * (key % 4);
        const size_t slot = (key * UINT64_C(11400714819323198485)) >> (64 - 21);
        if (dense) {
            const unsigned state = (table[key/4] >> shift) & 3;
            if (state) return state == 2;
        } else if ((cache[slot] >> 1) == key + 1) {
            return bool(cache[slot] & 1);
        }
        const bool hit = std::any_of(routes[a].chords.begin(), routes[a].chords.end(),
            [&](const Chord &u) {
                return std::any_of(routes[b].chords.begin(), routes[b].chords.end(),
                    [&](const Chord &v) { return collide(u,v); });
            });
        if (dense) table[key/4] |= (hit ? 2u : 1u) << shift;
        else cache[slot] = ((key + 1) << 1) | hit;
        return hit;
    };
    if (portfolio) {
        int bestScore;
        if (!(in >> bestScore)) return 2;
        using Domains = std::vector<std::vector<int>>;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        const int visitLimit = 20000;
        int visits = 0;
        std::vector<int> best(groups, -1);
        auto exhausted = [&] {
            return visits >= visitLimit || std::chrono::steady_clock::now() >= deadline;
        };
        auto search = [&](auto &&self, Domains domains, int score) -> void {
            if (exhausted()) return;
            ++visits;
            if (score > bestScore) {
                bestScore = score;
                best = choice;
            }
            int next = -1;
            int upper = score;
            for (int g = 0; g < groups; ++g) {
                if (domains[g].empty()) continue;
                upper += value[g];
                if (next < 0 || domains[g].size() < domains[next].size()) next = g;
            }
            if (upper <= bestScore || next < 0) return;

            auto options = std::move(domains[next]);
            domains[next].clear();
            for (int id : options) {
                if (exhausted() || upper <= bestScore) break;
                auto allowed = domains;
                int childUpper = score + value[next];
                for (int g = 0; g < groups; ++g) {
                    if (exhausted()) return;
                    auto &domain = allowed[g];
                    domain.erase(std::remove_if(domain.begin(), domain.end(), [&](int other) {
                        return incompatible(id, other);
                    }), domain.end());
                    if (!domain.empty()) childUpper += value[g];
                }
                if (childUpper <= bestScore) continue;
                choice[next] = id;
                self(self, std::move(allowed), score + value[next]);
                choice[next] = -1;
            }
            // Leaving a group uncovered can free several later groups.
            if (upper - value[next] > bestScore) self(self, std::move(domains), score);
        };
        search(search, available, 0);
        std::ofstream out(argv[2]);
        for (int g = 0; g < groups; ++g)
            out << (best[g] < 0 ? -1 : best[g] - available[g].front()) << " ";
        return 0;
    }
    if (front) {
        using Domains = std::vector<std::vector<int>>;
        auto feasible = [&](int faceLimit, double widthLimit, bool ordered) {
            Domains domains = available;
            for (auto &group : domains) {
                group.erase(std::remove_if(group.begin(), group.end(), [&](int id) {
                    return routes[id].misses > faceLimit || routes[id].worst > widthLimit;
                }), group.end());
                if (group.empty()) return false;
                std::stable_sort(group.begin(), group.end(), [&](int a, int b) {
                    return routes[a].worst < routes[b].worst;
                });
            }
            std::fill(choice.begin(), choice.end(), -1);
            int visits = 0;
            auto search = [&](auto &&self, const Domains &remaining) -> bool {
                if (++visits > 20000) return false;
                int next = -1;
                for (int g = 0; g < groups; ++g)
                    if (choice[g] < 0 && (next < 0 || remaining[g].size() < remaining[next].size()))
                        next = g;
                if (next < 0) return true;
                for (int id : remaining[next]) {
                    if (visits > 20000) break;
                    auto allowed = remaining;
                    choice[next] = id;
                    bool possible = true;
                    for (int g = 0; g < groups && possible; ++g) if (choice[g] < 0) {
                        auto &domain = allowed[g];
                        domain.erase(std::remove_if(domain.begin(), domain.end(), [&](int other) {
                            auto &a = routes[id], &b = routes[other];
                            bool swap = ordered && a.row == b.row && (a.pin-b.pin)*(a.slot-b.slot) < -1e-6;
                            return swap || incompatible(id, other);
                        }), domain.end());
                        possible = !domain.empty();
                    }
                    if (possible && self(self, allowed)) return true;
                    choice[next] = -1;
                }
                return false;
            };
            return search(search, domains);
        };
        std::vector<int> faceLimits;
        std::vector<double> widths;
        for (const auto &r : routes) {faceLimits.push_back(r.misses); widths.push_back(r.worst);}
        auto unique = [](auto &v) {
            std::sort(v.begin(), v.end());
            v.erase(std::unique(v.begin(), v.end()), v.end());
        };
        unique(faceLimits); unique(widths);
        for (int limit : faceLimits) for (bool ordered : {true, false}) {
            if (!feasible(limit, widths.back(), ordered)) continue;
            auto best = choice;
            int lo = 0, hi = static_cast<int>(widths.size()) - 1;
            while (lo < hi) {
                int mid = (lo + hi) / 2;
                if (feasible(limit, widths[mid], ordered)) {hi = mid; best = choice;}
                else lo = mid + 1;
            }
            std::ofstream out(argv[2]);
            for (int g = 0; g < groups; ++g) out << best[g] - available[g].front() << " ";
            return 0;
        }
        std::ofstream out(argv[2]);
        for (int g = 0; g < groups; ++g) out << "-1 ";
        return 0;
    }
    if(argc==4 && !ranked){
        std::ofstream conflicts(argv[3]);
        for(int g=0;g<groups;g++)for(int h=0;h<g;h++)
            for(int a:available[g])for(int b:available[h])
                if(incompatible(a,b))conflicts<<a<<" "<<b<<"\n";
        return 0;
    }
    std::iota(order.begin(),order.end(),0);
    std::mt19937 gen(53747);
    int best=-1;
    std::vector<int> saved;
    int maxScore=0;for(int g:order)if(!available[g].empty())maxScore+=value[g];
    std::tuple<int,double,double,double> bestCost;
    int lastGain=0;
    for(int round=0;round<25000 && (best<maxScore || ranked);round++){
        if(ranked && round-lastGain>400)break;
        if(round%40==0)std::fill(choice.begin(),choice.end(),-1);
        else if(round%5==0&&best>=0){
            choice=saved;
            for(int i=0;i<10;i++)choice[gen()%groups]=-1;
        }
        std::shuffle(order.begin(),order.end(),gen);
        for(int g:order){
            if(choice[g]>=0||available[g].empty())continue;
            auto options=available[g];
            if(!ranked || round%3==2)std::shuffle(options.begin(),options.end(),gen);
            int lowest=1000000,chosen=-1;
            std::vector<int> displaced;
            for(int id:options){
                int cost=0;std::vector<int> collisions;
                for(int h:order)if(choice[h]>=0&&incompatible(id,choice[h])){
                    cost+=value[h];collisions.push_back(h);if(cost>=lowest)break;
                }
                if(cost<lowest){lowest=cost;chosen=id;displaced=collisions;if(cost==0)break;}
            }
            if(lowest<value[g]||(lowest<=value[g]&&gen()%3==0)||(displaced.size()<=2&&gen()%32==0)){
                for(int h:displaced)choice[h]=-1;
                choice[g]=chosen;
            }
        }
        int score=0,count=0;for(int g:order)if(choice[g]>=0){score+=value[g];++count;}
        int misses=0, row=0; double pin=0,slot=0;
        double worst=0, lateral=0, length=0;
        if(ranked)for(int id:choice)if(id>=0){
            const Route &route=routes[id];
            misses+=route.misses; worst=std::max(worst,route.worst);
            lateral+=route.lateral; length+=route.length;
        }
        auto cost=std::make_tuple(misses,worst,lateral,length);
        if(score>best || (ranked && score==best && cost<bestCost)){
            lastGain=round;bestCost=cost;
            saved=choice;best=score;
            std::ofstream out(argv[2]);
            for(int g=0;g<groups;g++)out<<(choice[g]<0?-1:choice[g]-available[g].front())<<" ";
            std::cerr<<round<<" "<<count<<" "<<score<<"/"<<maxScore<<"\n";
        }
    }
}
