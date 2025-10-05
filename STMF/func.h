// Helper functions for STMF
#include <bits/stdc++.h>
#define int long long
using namespace std;
/////////////////////////////////////////////////////////////////// VARIABLES ///////////////////////////////////////////////////////////////////
// Constant numbers
double w = 2000, d = 1500, length = 2000; // width, depth, length
double re = 96; // sensors effective sensing radius
const double inf = 1e9; 
const double initial_energy = 100 * 7200; 
double Ec = 1;
double Es = 1;
double time_slot = 60;
double loss_per_sec = (Ec+Es)/time_slot; 
double K = 150;

// Variables
int n, m;
double min_y, max_y;
vector<int> adj[5002];
int capacity[5002][5002];
vector<int> parent(5002);
pair<pair<double, double>, double> sensors[5002]; // width, length, depth
pair<pair<double, double>, double> destination[5002]; // width, length, depth
double cost[5002][5002]; //cost[i][j] is energy cost between i-th destination and j-th sensor
int assign[5002];



/////////////////////////////////////////////////////////////////// GENERAL FUNCTIONS ///////////////////////////////////////////////////////////////////


// Calculate distance between sensor s and destination d
double calculate_distance(pair<pair<double, double>, double> s, pair<pair<double, double>, double> d)
{
    double r = (s.first.first - d.first.first) * (s.first.first - d.first.first) + (s.first.second - d.first.second) * (s.first.second - d.first.second) + (s.second - d.second) * (s.second - d.second);
    return K * sqrt(r);
}


// build cost matrix cost[m][n]
void build_cost_matrix()
{
    for (int i = 1; i <= m; i++)
        for (int j = 1; j <= n; j++)
            cost[i][j] = calculate_distance(destination[i], sensors[j]);
}


double minEdge()
{
    double minn = inf;
    for (int i = 1; i <= m; i++)
        for (int j = 1; j <= n; j++)
            minn = min(cost[i][j], minn);
    return minn;
}

double maxEdge()
{
    double maxx = 0;
    for (int i = 1; i <= m; i++)
        for (int j = 1; j <= n; j++)
            maxx = max(cost[i][j], maxx);
    return maxx;
}

void calculate_destinations(double cur_y)
{
    vector<double> col;
    vector<double> row;
    col.push_back(0);
    row.push_back(0);
    while (row.back() * re < d)
        row.push_back(row.back() + 2);
    while (col.back() * re < w)
        col.push_back(col.back() + 2);

    m = row.size() * col.size();
    pair<double, double> tmp_des[m + 1];
    int cnt = 1;
    for (double i : col)
        for (double j : row)
        {
            tmp_des[cnt] = make_pair(min(i * re, w), min(j * re, d));
            cnt++;
        }
    for (int i = 1; i <= m; i++)
    {
        destination[i] = make_pair(make_pair(tmp_des[i].first, cur_y), tmp_des[i].second);
    }
}

/////////////////////////////////////////////////////////////////// BOTTLENECK MATCHING ///////////////////////////////////////////////////////////////////

//Build graph for max flow
void make_graph(double w)
{
    // source is node number 0
    // destinations are nodes labeled from 1 to m
    // sensors are nodes labeled from m+1 to m+n
    // sink is node number 5001
    for (int i = 1; i <= n + m; i++)
    {
        adj[i].clear();
    }
    for (int i = 1; i <= m; i++)
        for (int j = 1; j <= n; j++)
        {   
            if (cost[i][j] > w)
            {
                capacity[i][j + m] = 0;
                capacity[j + m][i] = 0;
                continue;
            }
            adj[i].push_back(j + m);
            adj[j + m].push_back(i);
            capacity[i][j + m] = 1;
            capacity[j + m][i] = 0;
        }

    for (int i = 1; i <= m; i++)
    {
        capacity[0][i] = 1;
        capacity[i][0] = 0;
        adj[i].push_back(0);
    }

    for (int i = m + 1; i <= m + n; i++)
    {
        capacity[i][5001] = 1;
        capacity[5001][i] = 0;
        adj[i].push_back(5001);
    }
}

int bfs()
{ // source = 0, sink = 5001
    fill(parent.begin(), parent.end(), -2);
    parent[0] = -1;
    queue<pair<int, int> > q;
    q.push(make_pair(0, 1000000));
    while (!q.empty())
    {
        int v = q.front().first;
        int flow = q.front().second;
        q.pop();
        for (int u : adj[v])
        {
            if (parent[u] != -2 || capacity[v][u] == 0)
                continue;
            parent[u] = v;
            int new_flow = min(flow, capacity[v][u]);
            if (u == 5001)
                return new_flow;
            q.push(make_pair(u, new_flow));
        }
    }
    return 0;
}


// return max flow
int maxflow()
{  
    int flow = 0;
    int new_flow;
    while (true)
    {
        new_flow = bfs();
        if (new_flow == 0)
            break;
        flow += new_flow;
        int stop = 5001;
        while (stop != 0)
        {
            int prev = parent[stop];
            capacity[prev][stop] -= new_flow;
            capacity[stop][prev] += new_flow;
            stop = prev;
        }
    }
    return flow;
}

// Find bottleneck at barrier position cur_y
double calculate_bottleneck(double cur_y)
{   
    for (int i = 1; i <= m; i++)
        destination[i] = make_pair(make_pair(destination[i].first.first, cur_y), destination[i].second);
    build_cost_matrix();
    double l = minEdge(), r = maxEdge();
    double threshold = 1e-2; // precision
    while ((r - l) > threshold)
    { 
        double mid = (l + r) / 2;
        make_graph(mid);
        int ans = maxflow();
        if (ans == m)
            r = mid;
        else
            l = mid;
    }
    return r;
}
 
double objective_function(double l){
    return max(0.0, (initial_energy - calculate_bottleneck(l))/(loss_per_sec * 3600 * 24));
}