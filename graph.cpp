#include <iostream>
#include <vector>
#include <climits>
#include <string>
#include <stdexcept>
#include <utility>
#include <queue>
#include <algorithm>
#include <sstream>
#include <limits>

using namespace std;

enum class Color { WHITE, GRAY, BLACK };

class Vertex {
public:
    int id;
    Color color;
    int d;                      // Discovery time (DFS) / Distance (BFS)
    int f;                      // Finish time (DFS)
    Vertex* pi;                 // Predecessor pointer
    vector<Vertex*> neighbors;  // Adjacency list

    Vertex(int id)
        : id(id), color(Color::WHITE), d(INT_MAX), f(0), pi(nullptr) {}

    void reset() {
        color = Color::WHITE;
        d = INT_MAX;
        f = 0;
        pi = nullptr;
    }
};

class Graph {
private:
    bool isDirected;
    vector<Vertex*> vertices;
    void classifyEdgesVisit(Vertex* u, int& time) const;

    void resetAllVertices() const {
        for (const auto& v : vertices) {
            v->reset();
        }
    }

    Graph(int numVertices, bool directed) : isDirected(directed) {
        for (int i = 0; i < numVertices; i++) {
            vertices.push_back(new Vertex(i));
        }
    }

    void collectComponentDFS(Vertex* u, vector<int>& component)const;

public:
    Graph(Graph&& other) noexcept
        : isDirected(other.isDirected), vertices(move(other.vertices)) {}

    // Disable accidental shallow copies
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;

    ~Graph() {
        for (auto v : vertices) {
            delete v;
        }
    }

    void addEdge(int u, int v) {
        vertices[u]->neighbors.push_back(vertices[v]);
        if (!isDirected) {
            vertices[v]->neighbors.push_back(vertices[u]);
        }
    }

    void addDirectedEdge(int u, int v) {
        vertices[u]->neighbors.push_back(vertices[v]);
    }

    // 1. Conversions
    static Graph fromAdjList(const vector<vector<int>>& list, bool directed);
    static Graph fromAdjMatrix(const vector<vector<int>>& matrix, bool directed);
    static Graph fromIncidenceMatrix(const vector<vector<int>>& inc, bool directed);

    vector<vector<int>> toAdjList() const;
    vector<vector<int>> toAdjMatrix() const;
    vector<vector<int>> toIncidenceMatrix() const;
    void printAdjList() const;

    // 2 & 3. Traversals & Topo Sort
    void BFS(int start) const;
    void DFS() const;
    void DFSVisit(Vertex* u, int& t)const;
    vector<int> topologicalSort() const;
    void DFSVisitForTopoSort(Vertex* u, int& t, vector<int>& topoOrder) const;

    // 4. Transpose
    Graph transposeUsingList() const;
    vector<vector<int>> transposeUsingMatrix() const;

    // 5, 6, 9. Connectivity
    vector<vector<int>> getSCCs() const;
    vector<vector<int>> getConnectedComponents() const;
    string classifyConnectivity() const;

    // 7 & 8. Degrees
    void printDirectedDegrees() const;
    void printUndirectedDegrees() const;

    void classifyEdges() const;
};

Graph Graph::fromAdjList(const vector<vector<int>>& list, bool directed) {
    if (list.empty()) {
        throw invalid_argument("Graph must have at least one vertex.");
    }

    Graph g(list.size(), directed);
    for (int u = 0; u < (int)list.size(); ++u) {
        for (int v : list[u]) {
            g.addDirectedEdge(u, v);
        }
    }
    return g;
}

Graph Graph::fromAdjMatrix(const vector<vector<int>>& matrix, bool directed) {
    if (matrix.empty()) {
        throw invalid_argument("Graph must have at least one vertex.");
    }

    Graph g(matrix.size(), directed);
    for (int u = 0; u < (int)matrix.size(); ++u) {
        for (int v = 0; v < (int)matrix[u].size(); ++v) {
            if (matrix[u][v] != 0) {
                g.addDirectedEdge(u, v);
            }
        }
    }
    return g;
}

Graph Graph::fromIncidenceMatrix(const vector<vector<int>>& inc, bool directed) {
    if (inc.empty()) {
        throw invalid_argument("Graph must have at least one vertex.");
    }

    int numVertices = inc.size();
    int numEdges = inc[0].size();
    Graph g(numVertices, directed);

    for (int j = 0; j < numEdges; ++j) {
        int u = -1, v = -1;
        for (int i = 0; i < numVertices; ++i) {
            if (directed) {
                if (inc[i][j] == 1) u = i;
                else if (inc[i][j] == -1) v = i;
            } else {
                if (inc[i][j] == 1) {
                    if (u == -1) u = i;
                    else v = i;
                }
            }
        }
        if (u != -1 && v != -1) {
            if (directed) g.addDirectedEdge(u, v);
            else g.addEdge(u, v);
        }
    }
    return g;
}

vector<vector<int>> Graph::toAdjList() const {
    vector<vector<int>> adjList(vertices.size());
    for (const auto& v : vertices) {
        for (const auto& neighbor : v->neighbors) {
            adjList[v->id].push_back(neighbor->id);
        }
    }
    return adjList;
}

vector<vector<int>> Graph::toAdjMatrix() const {
    vector<vector<int>> adjMatrix(vertices.size(), vector<int>(vertices.size(), 0));
    for (const auto& v : vertices) {
        for (const auto& neighbor : v->neighbors) {
            adjMatrix[v->id][neighbor->id] = 1;
        }
    }
    return adjMatrix;
}

vector<vector<int>> Graph::toIncidenceMatrix() const {
    int numVertices = vertices.size();
    vector<pair<int, int>> edges;

    for (const auto& v : vertices) {
        for (const auto& neighbor : v->neighbors) {
            // Avoid counting undirected edges twice
            if (isDirected || v->id < neighbor->id) {
                edges.push_back({v->id, neighbor->id});
            }
        }
    }

    vector<vector<int>> incMatrix(numVertices, vector<int>(edges.size(), 0));
    for (int col = 0; col < (int)edges.size(); ++col) {
        int u = edges[col].first;
        int v = edges[col].second;
        incMatrix[u][col] = 1;
        incMatrix[v][col] = isDirected ? -1 : 1;
    }
    return incMatrix;
}

void Graph::printAdjList() const {
    for (const auto& v : vertices) {
        cout << v->id << ": ";
        for (const auto& neighbor : v->neighbors) {
            cout << neighbor->id << " ";
        }
        cout << endl;
    }
}

void Graph::BFS(int start)const{
    if(start<0 || start>=(int)vertices.size()){
        throw invalid_argument("Start vertex is out of bounds.");
    }
    resetAllVertices();
    Vertex* s = vertices[start];
    s->color = Color::GRAY;
    s->d = 0;
    s->pi = nullptr;
    queue<Vertex*> Q;
    Q.push(s);
    while(!Q.empty()){
        Vertex* u = Q.front();
        Q.pop();
        for(Vertex* v : u->neighbors){
            if(v->color == Color::WHITE){
                v->color = Color::GRAY;
                v->d = u->d + 1;
                v->pi = u;
                Q.push(v);
            }
        }
        u->color = Color::BLACK;
    }

}

void Graph::DFSVisit(Vertex* u, int& t)const{
    t++;
    u->d = t;
    u->color = Color::GRAY;

    for(Vertex* v: u->neighbors){
        if(v->color == Color::WHITE){
            v->pi= u;
            DFSVisit(v,t);
        }
    }
    u->color = Color::BLACK;
    t++;
    u->f = t;
}

void Graph::DFS()const{
    resetAllVertices();
    int time = 0;
    for(Vertex* u : vertices){
        if(u->color == Color::WHITE){
            DFSVisit(u,time);
        }
    }
    for (Vertex* u : vertices) {
        cout << "Vertex " << u->id << " -> d: " << u->d << ", f: " << u->f << endl;
    }
}

void Graph::DFSVisitForTopoSort(Vertex* u, int& t, vector<int>& topoOrder) const {
    t++;
    u->d = t;
    u->color = Color::GRAY;

    for (Vertex* v : u->neighbors) {
        if (v->color == Color::WHITE) {
            v->pi = u;
            DFSVisitForTopoSort(v, t, topoOrder);
        }
    }
    u->color = Color::BLACK;
    t++;
    u->f = t;
    topoOrder.push_back(u->id);
}
vector<int> Graph::topologicalSort() const{
    if(isDirected == false){
        throw logic_error("Topological sort is only applicable to directed graphs.");
    }
    int time = 0;

    vector<int> topoOrder;
    resetAllVertices();
    for(Vertex* u : vertices){
        if(u->color == Color::WHITE){
            DFSVisitForTopoSort(u,time,topoOrder);
        }
    }
    reverse(topoOrder.begin(), topoOrder.end());
    return topoOrder;
}

Graph Graph::transposeUsingList()const{
    Graph gt(vertices.size(),isDirected);
    for(const Vertex* u: vertices){
        for(const Vertex* v: u->neighbors){
            gt.addDirectedEdge(v->id,u->id);
        }
    }
    return gt;
}

vector<vector<int>> Graph::transposeUsingMatrix()const{
    vector<vector<int>> matrix = toAdjMatrix();
    for(auto u = 0;u<matrix.size();u++){
        for(int v= u+1;v<matrix.size();v++){
            swap(matrix[u][v],matrix[v][u]);
        }
    }
    return matrix;
}

void Graph::collectComponentDFS(Vertex* u, vector<int>& component)const{
    u->color = Color::GRAY;
    component.push_back(u->id);

    for(Vertex* v: u->neighbors){
        if(v->color == Color::WHITE){
            v->pi = u;
            collectComponentDFS(v,component);
        }
    }
    u->color = Color::BLACK;
}
vector<vector<int>> Graph::getConnectedComponents() const{
    if(isDirected){
        throw logic_error("Connected components apply to undirected graphs. Use getSCCs() for directed graphs.");
    }
    resetAllVertices();
    vector<vector<int>> components;
    for(Vertex* v: vertices){
        if(v->color == Color::WHITE){
            vector<int> component;
            collectComponentDFS(v,component);
            components.push_back(component);
        }
    }
    return components;
}

vector<vector<int>> Graph::getSCCs() const {
    if (!isDirected) {
        throw logic_error("SCCs are only defined for directed graphs.");
    }

    DFS();

    vector<pair<int, int>> finishingTimes;
    finishingTimes.reserve(vertices.size());
    for (Vertex* v : vertices) {
        finishingTimes.push_back({v->id, v->f});
    }

    sort(finishingTimes.begin(), finishingTimes.end(), [](const pair<int, int>& p, const pair<int, int>& q) {
        return p.second > q.second;
    });

    Graph gt = transposeUsingList();
    gt.resetAllVertices();

    vector<vector<int>> sccs;
    for (int i = 0; i < (int)finishingTimes.size(); i++) {
        int id = finishingTimes[i].first;
        Vertex* uT = gt.vertices[id];
        if (uT->color == Color::WHITE) {
            vector<int> scc;
            gt.collectComponentDFS(uT, scc);
            sccs.push_back(scc);
        }
    }
    return sccs;
}

string Graph::classifyConnectivity()const{
    if(!isDirected){
        throw logic_error("Connectivity classification is for directed graphs.");
    }
    if(vertices.empty()){
        return "graph empty";
    }

    int totalSSCs = getSCCs().size();

    if(totalSSCs == 1){
        return "Strongly Connected";
    }
    else{
        return "Weakly Connected";
    }

}

void Graph::printDirectedDegrees() const{
    if(!isDirected){
        throw logic_error("Directed degrees are only applicable to directed graphs.");
    }

    int V = vertices.size();
    vector<int> inDegree(V, 0);
    vector<int> outDegree(V,0);
    bool hasSelfLoop = false;
    for(const Vertex* u : vertices){
        outDegree[u->id] = u->neighbors.size();
        for (const Vertex* v : u->neighbors) {
            if (u->id == v->id) hasSelfLoop = true;
            inDegree[v->id]++;
        }
    }

    int totalEdges = 0;
    for(int i = 0; i < V; ++i) {
        cout << "Vertex " << i << ": In-Degree = " << inDegree[i] << ", Out-Degree = " << outDegree[i] << endl;
        totalEdges += outDegree[i];
    }


    bool isComplete = !hasSelfLoop && (totalEdges == V * (V - 1));

    for(int i = 0;i<V && isComplete;i++){
        if (inDegree[i] != V - 1 || outDegree[i] != V - 1) {
            isComplete = false;
        }
    }

    cout << "Total Edges: " << totalEdges << "\n";
    cout << "Complete Directed Graph: " << (isComplete ? "Yes" : "No") << "\n";
}
void Graph::printUndirectedDegrees() const{
    if(isDirected){
        throw logic_error("Undirected degrees are only applicable to undirected graphs.");
    }

    int V = vertices.size();
    int totalDegreeSum = 0;
    bool hasSelfLoop = false;
    bool isComplete = (V > 0);

    for(Vertex* v : vertices){
        int deg = v->neighbors.size();
        totalDegreeSum+= deg;

        for(Vertex* u: v->neighbors){
            if(v->id == u->id){
                hasSelfLoop = true;
            }
        }

        if(deg != V-1){
            isComplete = false;
        }
    }

    if (hasSelfLoop) isComplete = false;

    cout << "Total Degree Sum (2|E|): " << totalDegreeSum
         << " | Total Edges (|E|): " << (totalDegreeSum / 2) << "\n";
    cout << "Complete Undirected Graph: " << (isComplete ? "Yes" : "No") << "\n";
}

void Graph::classifyEdgesVisit(Vertex* u, int& time)const{
    time++;
    u->id = time;
    u->color = Color::GRAY;
    for(Vertex* v: u->neighbors){
        if(isDirected){
            if(v->color == Color::WHITE){
                cout << "Tree Edge: (" << u->id << ", " << v->id << ")\n";
                v->pi = u;
                classifyEdgesVisit(v,time);
            } else if(v->color == Color::GRAY){
                cout << "Back Edge: (" << u->id << ", " << v->id << ")\n";
            } else if(v->color == Color::BLACK){
                if(u->d < v->d){
                    cout << "Forward Edge: (" << u->id << ", " << v->id << ")\n";
                } else {
                    cout << "Cross Edge: (" << u->id << ", " << v->id << ")\n";
                }
            }
        }
        else{
            if(v->color == Color::WHITE){
                cout << "Tree Edge: (" << u->id << ", " << v->id << ")\n";
                v->pi = u;
                classifyEdgesVisit(v,time);
            } else if(v->color == Color::GRAY){
                cout << "Back Edge: (" << u->id << ", " << v->id << ")\n";
            }
        }
    }
    u->color = Color::BLACK;
    time++;
    u->f = time;
}

void Graph::classifyEdges() const{
    resetAllVertices();
    int time = 0;
    for(Vertex* u: vertices){
        if(u->color == Color::WHITE){
            classifyEdgesVisit(u,time);
        }
    }
}


// Helper: splits a comma-separated (or space-separated) line into integers
vector<int> parseLine(const string& line) {
    vector<int> values;
    stringstream ss(line);
    string token;
    while (getline(ss, token, ',')) {
        // Trim whitespace
        size_t start = token.find_first_not_of(" \t\r\n");
        if (start == string::npos) continue;
        size_t end = token.find_last_not_of(" \t\r\n");
        values.push_back(stoi(token.substr(start, end - start + 1)));
    }
    return values;
}

Graph readGraphFromStream(istream& in, bool isConsole = true) {
    int repType;
    int directedFlag;
    int numVertices;

    if (isConsole) {
        cout << "Select Representation:\n"
             << "  1. Adjacency List\n"
             << "  2. Adjacency Matrix\n"
             << "  3. Incidence Matrix\n"
             << "Choice: ";
    }
    in >> repType;

    if (isConsole) cout << "Graph Type (1 = Directed, 0 = Undirected): ";
    in >> directedFlag;
    bool isDirected = (directedFlag == 1);

    if (isConsole) cout << "Number of vertices: ";
    in >> numVertices;
    in.ignore(numeric_limits<streamsize>::max(), '\n');

    if (repType == 1) {
        // --- 1. ADJACENCY LIST ---
        int oneBasedFlag = 1;
        if (isConsole) {
            cout << "Are vertex IDs 1-based? (1 = Yes [e.g. 1,2,3], 0 = No [0-based]): ";
            in >> oneBasedFlag;
            in.ignore(numeric_limits<streamsize>::max(), '\n');
            cout << "Enter " << numVertices << " lines (comma-separated neighbors, blank line for none):\n";
        }

        vector<vector<int>> adjList(numVertices);
        for (int u = 0; u < numVertices; ++u) {
            string line;
            getline(in, line);
            for (int v : parseLine(line)) {
                int target = (oneBasedFlag == 1) ? (v - 1) : v;
                if (target < 0 || target >= numVertices) {
                    throw out_of_range("Vertex index out of range in adjacency list.");
                }
                adjList[u].push_back(target);
            }
        }
        return Graph::fromAdjList(adjList, isDirected);

    } else if (repType == 2) {
        // --- 2. ADJACENCY MATRIX (V x V) ---
        if (isConsole) {
            cout << "Enter " << numVertices << "x" << numVertices << " matrix (comma-separated):\n";
        }

        vector<vector<int>> matrix(numVertices);
        for (int u = 0; u < numVertices; ++u) {
            string line;
            getline(in, line);
            matrix[u] = parseLine(line);
            if ((int)matrix[u].size() != numVertices) {
                throw invalid_argument("Row size does not match number of vertices.");
            }
        }
        return Graph::fromAdjMatrix(matrix, isDirected);

    } else if (repType == 3) {
        // --- 3. INCIDENCE MATRIX (V x E) ---
        if (isConsole) {
            cout << "Enter " << numVertices << " rows of incidence matrix (comma-separated):\n";
        }

        vector<vector<int>> inc(numVertices);
        for (int i = 0; i < numVertices; ++i) {
            string line;
            getline(in, line);
            inc[i] = parseLine(line);
            if (i > 0 && inc[i].size() != inc[0].size()) {
                throw invalid_argument("Inconsistent number of edge columns in incidence matrix.");
            }
        }
        return Graph::fromIncidenceMatrix(inc, isDirected);
    }

    throw invalid_argument("Invalid representation type selected.");
}

int main() {
    try {
        Graph g = readGraphFromStream(cin, true);
        cout << "Graph successfully created.\n";
        g.printAdjList();
    } catch (const exception& e) {
        cerr << "Error: " << e.what() << endl;
    }

    return 0;
}