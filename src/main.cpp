#include "httplib.h"
#include "ch.h"
#include <chrono>

int nearest(const Graph& g, double la, double lo) {      // brute force; upgrade to grid/KD-tree later
    int b = 0; double bd = 1e18;
    for (int i = 0; i < g.n; i++) {
        double d = haversine(la, lo, g.lat[i], g.lon[i]);
        if (d < bd) { bd = d; b = i; }
    }
    return b;
}

string toJson(const Graph& g, const Result& r, double us) {
    ostringstream o; o << "{\"timeUs\":" << us << ",\"settled\":" << r.settled
        << ",\"seconds\":" << r.cost / 10.0 << ",\"path\":[";
    for (size_t i = 0; i < r.path.size(); i++)
        o << (i ? "," : "") << "[" << g.lat[r.path[i]] << "," << g.lon[r.path[i]] << "]";
    o << "],\"explored\":[";
    size_t step = max<size_t>(1, r.explored.size() / 3000);   // thin out for the browser
    bool first = true;
    for (size_t i = 0; i < r.explored.size(); i += step) {
        o << (first ? "" : ",") << "[" << g.lat[r.explored[i]] << "," << g.lon[r.explored[i]] << "]";
        first = false;
    }
    o << "]}";
    return o.str();
}

int main() {
    Graph g = loadOSM("data/mysuru.json");
    cout << "Nodes: " << g.n << "\nBuilding CH...\n";
    auto t0 = chrono::steady_clock::now();
    CH ch; ch.build(g);
    cout << "CH built in " << chrono::duration<double>(chrono::steady_clock::now() - t0).count() << " s\n";

    httplib::Server svr;
    svr.set_mount_point("/", "./web");
    svr.Get("/route", [&](const httplib::Request& q, httplib::Response& res) {
        int s = nearest(g, stod(q.get_param_value("slat")), stod(q.get_param_value("slon")));
        int t = nearest(g, stod(q.get_param_value("elat")), stod(q.get_param_value("elon")));
        auto run = [&](function<Result()> f) {
            auto a = chrono::steady_clock::now();
            Result r = f();
            double us = chrono::duration<double, micro>(chrono::steady_clock::now() - a).count();
            return toJson(g, r, us);
        };
        string body = "{\"dijkstra\":" + run([&]{ return shortest(g, s, t, false); }) +
                      ",\"astar\":"    + run([&]{ return shortest(g, s, t, true); }) +
                      ",\"ch\":"       + run([&]{ return ch.query(s, t); }) + "}";
        res.set_content(body, "application/json");
    });
    cout << "Open http://localhost:8080\n";
    svr.listen("0.0.0.0", 8080);
}