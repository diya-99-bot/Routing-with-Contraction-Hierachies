#pragma once
#include "dijkstra.h"

struct CH {
    Graph g;                        // copy: original edges + shortcuts
    vector<int> rank;
    vector<char> contracted;
    // witness-search scratch space (timestamped to avoid re-clearing)
    vector<long long> wd; vector<int> wstamp; int stamp = 0;

    // insert or improve edge u->x
    void addShortcut(int u, int x, int w, int mid) {
        for (auto& e : g.out[u]) if (e.to == x) {
            if (e.w <= w) return;
            e.w = w; e.mid = mid;
            for (auto& r : g.in[x]) if (r.to == u) { r.w = w; r.mid = mid; }
            return;
        }
        g.out[u].push_back({x, w, mid});
        g.in[x].push_back({u, w, mid});
    }

    // local Dijkstra from u, ignoring 'skip', stopping beyond 'limit'
    long long witness(int u, int target, int skip, long long limit) {
        stamp++;
        using P = pair<long long,int>;
        priority_queue<P, vector<P>, greater<P>> pq;
        wd[u] = 0; wstamp[u] = stamp; pq.push({0, u});
        int settled = 0;
        while (!pq.empty() && settled < 400) {
            auto [d, a] = pq.top(); pq.pop();
            if (d > wd[a]) continue;
            if (d > limit) break;
            if (a == target) return d;
            settled++;
            for (auto& e : g.out[a]) {
                if (e.to == skip || contracted[e.to]) continue;
                long long nd = d + e.w;
                if (nd > limit) continue;
                if (wstamp[e.to] != stamp || nd < wd[e.to]) {
                    wstamp[e.to] = stamp; wd[e.to] = nd; pq.push({nd, e.to});
                }
            }
        }
        return LLONG_MAX / 4;
    }

    // contract v; if simulate, only count the shortcuts that would be added
    int contract(int v, bool simulate) {
        int count = 0;
        for (auto& ie : g.in[v]) {
            int u = ie.to; if (contracted[u]) continue;
            for (auto& oe : g.out[v]) {
                int x = oe.to; if (contracted[x] || x == u) continue;
                long long cost = (long long)ie.w + oe.w;
                if (witness(u, x, v, cost) > cost) {
                    count++;
                    if (!simulate) addShortcut(u, x, (int)cost, v);
                }
            }
        }
        return count;
    }

    int priority(int v, const vector<int>& delNeighbors) {
        int deg = 0;
        for (auto& e : g.in[v])  if (!contracted[e.to]) deg++;
        for (auto& e : g.out[v]) if (!contracted[e.to]) deg++;
        return 2 * (contract(v, true) - deg) + delNeighbors[v];   // edge difference + deleted neighbours
    }

    void build(const Graph& orig) {
        g = orig; int n = g.n;
        rank.assign(n, 0); contracted.assign(n, 0);
        wd.assign(n, 0); wstamp.assign(n, 0);
        vector<int> delN(n, 0);
        using P = pair<int,int>;
        priority_queue<P, vector<P>, greater<P>> pq;
        for (int v = 0; v < n; v++) pq.push({priority(v, delN), v});
        int r = 0;
        while (!pq.empty()) {
            auto [p, v] = pq.top(); pq.pop();
            int np = priority(v, delN);                 // lazy update
            if (!pq.empty() && np > pq.top().first) { pq.push({np, v}); continue; }
            contract(v, false);
            contracted[v] = 1; rank[v] = r++;
            for (auto& e : g.in[v])  delN[e.to]++;
            for (auto& e : g.out[v]) delN[e.to]++;
        }
    }

    // original-edge expansion of a shortcut u->x
    void unpack(int u, int x, vector<int>& path) {
        const Edge* best = nullptr;
        for (auto& e : g.out[u]) if (e.to == x && (!best || e.w < best->w)) best = &e;
        if (best->mid == -1) { path.push_back(x); return; }
        unpack(u, best->mid, path);
        unpack(best->mid, x, path);
    }

    Result query(int s, int t) {
        const long long INF = LLONG_MAX / 4;
        int n = g.n;
        vector<long long> df(n, INF), db(n, INF);
        vector<int> pf(n, -1), pb(n, -1);
        using P = pair<long long,int>;
        priority_queue<P, vector<P>, greater<P>> qf, qb;
        df[s] = 0; db[t] = 0; qf.push({0, s}); qb.push({0, t});
        long long best = INF; int meet = -1;
        Result res;
        auto step = [&](priority_queue<P, vector<P>, greater<P>>& q,
                        vector<long long>& d, vector<long long>& other,
                        vector<int>& par, bool forward) {
            auto [du, u] = q.top(); q.pop();
            if (du > d[u]) return;
            res.settled++; res.explored.push_back(u);
            if (other[u] < INF && du + other[u] < best) { best = du + other[u]; meet = u; }
            auto& adj = forward ? g.out[u] : g.in[u];
            for (auto& e : adj) {
                if (rank[e.to] < rank[u]) continue;     // upward edges only
                long long nd = du + e.w;
                if (nd < d[e.to]) { d[e.to] = nd; par[e.to] = u; q.push({nd, e.to}); }
            }
        };
        while (!qf.empty() || !qb.empty()) {
            bool fOk = !qf.empty() && qf.top().first < best;
            bool bOk = !qb.empty() && qb.top().first < best;
            if (!fOk && !bOk) break;
            if (fOk) step(qf, df, db, pf, true);
            if (bOk) step(qb, db, df, pb, false);
        }
        if (meet == -1) return res;
        res.cost = best;
        vector<int> up, down;                           // s ... meet ... t in the CH graph
        for (int v = meet; v != -1; v = pf[v]) up.push_back(v);
        reverse(up.begin(), up.end());
        for (int v = pb[meet]; v != -1; v = pb[v]) down.push_back(v);
        up.insert(up.end(), down.begin(), down.end());
        res.path.push_back(up[0]);
        for (size_t i = 0; i + 1 < up.size(); i++) unpack(up[i], up[i+1], res.path);
        return res;
    }
};