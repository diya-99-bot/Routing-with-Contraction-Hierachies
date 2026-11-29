#pragma once
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <bits/stdc++.h>
#include "json.hpp"
using namespace std;

struct Edge { int to; int w; int mid; };   // mid = -1 for an original edge

struct Graph {
    int n = 0;
    vector<double> lat, lon;
    vector<vector<Edge>> out, in;          // in[v] holds edges reversed: {from, w}
};

inline double haversine(double a1, double o1, double a2, double o2) {
    const double R = 6371000, d = M_PI / 180;
    double dA = (a2 - a1) * d, dO = (o2 - o1) * d;
    double h = sin(dA/2)*sin(dA/2) + cos(a1*d)*cos(a2*d)*sin(dO/2)*sin(dO/2);
    return 2 * R * asin(sqrt(h));
}

inline double speedKmh(const string& hw) {
    if (hw == "motorway" || hw == "trunk") return 80;
    if (hw == "primary") return 50;
    if (hw == "secondary") return 40;
    if (hw == "tertiary") return 35;
    if (hw == "residential" || hw == "unclassified") return 25;
    return 15;
}

inline Graph loadOSM(const string& file) {
    ifstream f(file);
    nlohmann::json j; f >> j;
    Graph g;
    unordered_map<long long,int> idx;
    for (auto& e : j["elements"])
        if (e["type"] == "node") {
            idx[e["id"]] = g.n++;
            g.lat.push_back(e["lat"]); g.lon.push_back(e["lon"]);
        }
    g.out.resize(g.n); g.in.resize(g.n);
    auto addEdge = [&](int u, int v, int w) {
        if (u == v) return;
        g.out[u].push_back({v, w, -1});
        g.in[v].push_back({u, w, -1});
    };
    for (auto& e : j["elements"]) {
        if (e["type"] != "way") continue;
        auto& tags = e["tags"];
        string hw = tags.value("highway", "");
        string ow = tags.value("oneway", "no");
        bool round = tags.value("junction", "") == "roundabout";
        bool fwd = true, bwd = !(ow == "yes" || ow == "1" || round);
        if (ow == "-1") { fwd = false; bwd = true; }
        double sp = speedKmh(hw) / 3.6;                 // m/s
        auto& nd = e["nodes"];
        for (size_t i = 0; i + 1 < nd.size(); i++) {
            int u = idx[nd[i]], v = idx[nd[i+1]];
            double d = haversine(g.lat[u], g.lon[u], g.lat[v], g.lon[v]);
            int w = max(1, (int)(d / sp * 10));         // tenths of a second
            if (fwd) addEdge(u, v, w);
            if (bwd) addEdge(v, u, w);
        }
    }
    return g;
}