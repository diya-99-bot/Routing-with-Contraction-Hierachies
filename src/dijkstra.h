#pragma once
#include "graph.h"

struct Result {
    vector<int> path;
    long long cost = -1;
    int settled = 0;
    vector<int> explored;     // for visualisation
};

inline Result shortest(const Graph& g, int s, int t, bool useAstar) {
    const double maxSpeed = 80 / 3.6;     // matches fastest road, keeps h admissible
    auto h = [&](int v) -> long long {
        if (!useAstar) return 0;
        return (long long)(haversine(g.lat[v], g.lon[v], g.lat[t], g.lon[t]) / maxSpeed * 10);
    };
    const long long INF = LLONG_MAX / 4;
    vector<long long> dist(g.n, INF);
    vector<int> par(g.n, -1);
    using P = pair<long long,int>;
    priority_queue<P, vector<P>, greater<P>> pq;
    Result r;
    dist[s] = 0; pq.push({h(s), s});
    vector<char> done(g.n, 0);
    while (!pq.empty()) {
        auto [key, u] = pq.top(); pq.pop();
        if (done[u]) continue;
        done[u] = 1; r.settled++; r.explored.push_back(u);
        if (u == t) break;
        for (auto& e : g.out[u]) {
            long long nd = dist[u] + e.w;
            if (nd < dist[e.to]) {
                dist[e.to] = nd; par[e.to] = u;
                pq.push({nd + h(e.to), e.to});
            }
        }
    }
    if (dist[t] >= INF) return r;
    r.cost = dist[t];
    for (int v = t; v != -1; v = par[v]) r.path.push_back(v);
    reverse(r.path.begin(), r.path.end());
    return r;
}