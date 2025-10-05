#include <bits/stdc++.h>
#include "func.h"
#define int long long
using namespace std;
signed main()
{
    clock_t start, stop;
    ios_base::sync_with_stdio(0);
    cin.tie(NULL), cout.tie(NULL);
    cin >> n;                                   // n sensors and m destinations
    double max_length = 0, min_length = length; // for sensors
    for (int i = 1; i <= n; i++)
    {
        double x, y, z; // width, length, depth
        cin >> x >> y >> z;
        max_length = max(max_length, y);
        min_length = min(min_length, y);
        sensors[i] = make_pair(make_pair(x, y), z);
    }
    start = clock();
    double cur_y = length / 3;
    calculate_destinations(cur_y);

    build_cost_matrix();

    for (int i = 1; i <= m; i++)
    {
        adj[0].push_back(i);
    }
    for (int j = m + 1; j <= n + m; j++)
    {
        adj[5001].push_back(j);
    }
    double ans = 0;
    for (double i = min_length; i <= max_length; i += 5)
        ans = max(ans, objective_function(i));
    stop = clock();
    cout << "Best barrier lifetime: " << ans << '\n';
    cout << "Time consumed: " << ((double)(stop - start) * 1000 / CLOCKS_PER_SEC) << '\n';
    return 0;
}