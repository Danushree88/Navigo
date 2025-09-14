#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <string.h>
#include <math.h>

#define MAX_STOPS 100
#define MAX_BUSES 10
#define MAX_NAME_LENGTH 50

typedef struct {
    int vertex;
    int weight;
} Edge;

typedef struct {
    int V;
    Edge **adj;
    int *adjSize;
} Graph;

typedef struct {
    int vertex;
    int fScore;
} PriorityNode;

typedef struct {
    PriorityNode nodes[MAX_STOPS];
    int size;
} PriorityQueue;

typedef struct {
    int id;
    int capacity;
} Bus;

int coveredStops[MAX_STOPS] = {0};

Graph* createGraph(int vertices) {
    Graph *graph = (Graph *)malloc(sizeof(Graph));
    graph->V = vertices;
    graph->adj = (Edge **)malloc(vertices * sizeof(Edge *));
    graph->adjSize = (int *)malloc(vertices * sizeof(int));

    for (int i = 0; i < vertices; i++) {
        graph->adj[i] = (Edge *)malloc(MAX_STOPS * sizeof(Edge));
        graph->adjSize[i] = 0;
    }

    return graph;
}

void addEdge(Graph *graph, int u, int v, int weight) {
    graph->adj[u][graph->adjSize[u]].vertex = v;
    graph->adj[u][graph->adjSize[u]].weight = weight;
    graph->adjSize[u]++;

    graph->adj[v][graph->adjSize[v]].vertex = u;
    graph->adj[v][graph->adjSize[v]].weight = weight;
    graph->adjSize[v]++;
}

// Priority Queue functions for A* Search
void push(PriorityQueue *pq, int vertex, int fScore) {
    pq->nodes[pq->size].vertex = vertex;
    pq->nodes[pq->size].fScore = fScore;
    pq->size++;
}

int pop(PriorityQueue *pq) {
    int minIdx = 0;
    for (int i = 1; i < pq->size; i++) {
        if (pq->nodes[i].fScore < pq->nodes[minIdx].fScore) {
            minIdx = i;
        }
    }
    int minVertex = pq->nodes[minIdx].vertex;
    pq->nodes[minIdx] = pq->nodes[pq->size - 1];
    pq->size--;
    return minVertex;
}

int heuristic(int u, int v) {
    return abs(u - v);  // Placeholder heuristic function
}

void aStar(Graph *graph, int source, int target, int *dist, int *parent) {
    PriorityQueue pq;
    pq.size = 0;

    int *fScore = (int *)malloc(graph->V * sizeof(int));
    for (int i = 0; i < graph->V; i++) {
        dist[i] = INT_MAX;
        fScore[i] = INT_MAX;
        parent[i] = -1;
    }
    dist[source] = 0;
    fScore[source] = heuristic(source, target);
    push(&pq, source, fScore[source]);

    while (pq.size > 0) {
        int u = pop(&pq);
        if (u == target) break;

        for (int i = 0; i < graph->adjSize[u]; i++) {
            Edge edge = graph->adj[u][i];
            int v = edge.vertex;
            int tentativeGScore = dist[u] + edge.weight;

            if (tentativeGScore < dist[v]) {
                parent[v] = u;
                dist[v] = tentativeGScore;
                fScore[v] = dist[v] + heuristic(v, target);
                push(&pq, v, fScore[v]);
            }
        }
    }
    free(fScore);
}

void printPath(int node, int *parent) {
    if (node == -1) return;
    printPath(parent[node], parent);
    printf("%d ", node);
}

void freeGraph(Graph *graph) {
    for (int i = 0; i < graph->V; i++) {
        free(graph->adj[i]);
    }
    free(graph->adj);
    free(graph->adjSize);
    free(graph);
}

typedef struct {
    Graph *graph;
    char busStops[MAX_STOPS][MAX_NAME_LENGTH];
    int numStops;
    int peopleAtStop[MAX_STOPS];  // People waiting at each stop
    Bus buses[MAX_BUSES];         // Array of buses
    int numBuses;
} BusTransportApp;

BusTransportApp* createBusTransportApp(int stops) {
    BusTransportApp *app = (BusTransportApp *)malloc(sizeof(BusTransportApp));
    app->numStops = stops;
    app->numBuses = 0;
    app->graph = createGraph(stops);
    for (int i = 0; i < stops; i++) {
        strcpy(app->busStops[i], "");
        app->peopleAtStop[i] = 0;
    }
    return app;
}

void addBusStop(BusTransportApp *app, int stopID, const char *name) {
    strncpy(app->busStops[stopID], name, MAX_NAME_LENGTH - 1);
}

void setPeopleAtStop(BusTransportApp *app, int stopID, int people) {
    app->peopleAtStop[stopID] = people;
}

void addBus(BusTransportApp *app, int id, int capacity) {
    if (app->numBuses < MAX_BUSES) {
        app->buses[app->numBuses].id = id;
        app->buses[app->numBuses].capacity = capacity;
        app->numBuses++;
    } else {
        printf("Maximum number of buses reached.\n");
    }
}

void assignBusToPath(BusTransportApp *app, int busID, int target, int *coveredStops, int **busPaths, int *busPathLengths) {
    int *dist = (int *)malloc(app->numStops * sizeof(int));
    int *parent = (int *)malloc(app->numStops * sizeof(int));
    int startStop = -1;
    int totalPeople = 0;

    // Find the first uncovered stop to use as a source for the bus
    for (int i = 0; i < app->numStops; i++) {
        if (!coveredStops[i]) {
            startStop = i;
            break;
        }
    }

    // If all stops are covered, print a message and set bus path to NULL
    if (startStop == -1) {
        printf("All stops have been covered. No additional buses are needed.\n");
        busPaths[busID] = NULL;
        busPathLengths[busID] = 0;
        free(dist);
        free(parent);
        return;
    }

    // Run A* search from the selected startStop to the target
    aStar(app->graph, startStop, target, dist, parent);

    // Check if a path to target was found
    if (dist[target] != INT_MAX) {
        int current = target;
        int path[app->numStops];
        int pathIndex = 0;

        // Backtrack to form the path from startStop to target, including only uncovered stops
        while (current != -1) {
            if (!coveredStops[current]) {  // Include only uncovered stops
                path[pathIndex++] = current;
                totalPeople += app->peopleAtStop[current];
                coveredStops[current] = 1;  // Mark stop as covered
            }
            current = parent[current];
        }

        // Allocate memory for bus path and store in reverse order (from startStop to target)
        busPaths[busID] = (int *)malloc(pathIndex * sizeof(int));
        busPathLengths[busID] = pathIndex;
        for (int i = 0; i < pathIndex; i++) {
            busPaths[busID][i] = path[pathIndex - 1 - i];
        }

        // Check if the bus capacity can accommodate the total people on this path
        for (int i = 0; i < app->numBuses; i++) {
            if (app->buses[i].id == busID) {
                if (totalPeople <= app->buses[i].capacity) {
                    printf("Bus %d can take this route with %d people within its capacity of %d.\n", busID, totalPeople, app->buses[i].capacity);
                } else {
                    printf("Bus %d capacity is insufficient for %d people on this path.\n", busID, totalPeople);
                }
                break;
            }
        }
    } else {
        // If no path is found, indicate so and ensure no path is allocated for this bus
        printf("No path exists from %d to %d for Bus %d.\n", startStop, target, busID);
        busPaths[busID] = NULL;
        busPathLengths[busID] = 0;
    }

    free(dist);
    free(parent);
}


void printAllBusPaths(int numBuses, int **busPaths, int *busPathLengths) {
    for (int busID = 0; busID < numBuses; busID++) {
        if (busPaths[busID] != NULL && busPathLengths[busID] > 0) {  // Only print if valid
            printf("Bus %d Path: ", busID);
            for (int j = 0; j < busPathLengths[busID]; j++) {
                printf("%d ", busPaths[busID][j]);
            }
            printf("\n");
        }
    }
}



void freeBusTransportApp(BusTransportApp *app) {
    freeGraph(app->graph);
    free(app);
}

void addRoute(BusTransportApp *app, int u, int v, int distance) {
    addEdge(app->graph, u, v, distance);
    printf("Route added between %s and %s with distance %d.\n", app->busStops[u], app->busStops[v], distance);
}

void calculateShortestPaths(BusTransportApp *app, int source, int target) {
    int *dist = (int *)malloc(app->numStops * sizeof(int));
    int *parent = (int *)malloc(app->numStops * sizeof(int));

    aStar(app->graph, source, target, dist, parent);
    if (dist[target] == INT_MAX) {
        printf("No path exists between %s and %s.\n", app->busStops[source], app->busStops[target]);
    } else {
        printf("Shortest path from %s to %s with distance %d:\n", app->busStops[source], app->busStops[target], dist[target]);
        printPath(target, parent);
        printf("\n");
    }

    free(dist);
    free(parent);
}


void showGraphLayout(BusTransportApp *app) {
    printf("\n--- Current Graph Layout ---\n");
    for (int i = 0; i < app->numStops; i++) {
        printf("Bus Stop %d: %s, People Waiting: %d\n", i, app->busStops[i], app->peopleAtStop[i]);
        for (int j = 0; j < app->graph->adjSize[i]; j++) {
            int neighbor = app->graph->adj[i][j].vertex;
            int distance = app->graph->adj[i][j].weight;
            printf("   -> Connected to %s (Distance: %d)\n", app->busStops[neighbor], distance);
        }
    }
}

void showMenu() {
    printf("\n--- Bus Transport App Menu ---\n");
    printf("1. Add a Bus Stop\n");
    printf("2. Set People at Bus Stop\n");
    printf("3. Add a Route\n");
    printf("4. Add a Bus with Specific Capacity\n");
    printf("5. Assign Bus to Path (A* Search)\n");
    printf("6. View Current Graph Layout\n");
    printf("7. Exit\n");
    printf("Enter your choice: ");
}

int main() {
    int numStops;
    printf("Enter number of bus stops: ");
    scanf("%d", &numStops);

    BusTransportApp *app = createBusTransportApp(numStops);

    int *coveredStops = (int *)calloc(numStops, sizeof(int)); // Tracks covered stops
    int **busPaths = (int **)malloc(app->numBuses * sizeof(int *)); // Stores paths for each bus
    int *busPathLengths = (int *)malloc(app->numBuses * sizeof(int));

    int choice;
    do {
        showMenu();
        scanf("%d", &choice);

        switch (choice) {
            case 1: {
                int stopID;
                char name[MAX_NAME_LENGTH];
                printf("Enter Bus Stop ID (0 to %d): ", numStops - 1);
                scanf("%d", &stopID);
                if (stopID >= 0 && stopID < numStops) {
                    printf("Enter name for Bus Stop %d: ", stopID);
                    scanf("%s", name);
                    addBusStop(app, stopID, name);
                } else {
                    printf("Invalid Bus Stop ID.\n");
                }
                break;
            }
            case 2: {
                int stopID, people;
                printf("Enter Bus Stop ID (0 to %d): ", numStops - 1);
                scanf("%d", &stopID);
                if (stopID >= 0 && stopID < numStops) {
                    printf("Enter number of people waiting at Bus Stop %d: ", stopID);
                    scanf("%d", &people);
                    setPeopleAtStop(app, stopID, people);
                } else {
                    printf("Invalid Bus Stop ID.\n");
                }
                break;
            }
            case 3: {
                int u, v, distance;
                printf("Enter route (start stop, end stop, distance): ");
                scanf("%d %d %d", &u, &v, &distance);
                if (u >= 0 && u < numStops && v >= 0 && v < numStops) {
                    addEdge(app->graph, u, v, distance);
                } else {
                    printf("Invalid Bus Stop ID(s).\n");
                }
                break;
            }
            case 4: {
                int busID, capacity;
                printf("Enter Bus ID: ");
                scanf("%d", &busID);
                printf("Enter Capacity for Bus %d: ", busID);
                scanf("%d", &capacity);
                addBus(app, busID, capacity);
                break;
            }
            case 5: {
                int targetStop;
                printf("Enter the destination bus stop ID: ");
                scanf("%d", &targetStop);

                if (targetStop >= 0 && targetStop < numStops) {
                    for (int busID = 0; busID < app->numBuses; busID++) {
                        assignBusToPath(app, busID, targetStop, coveredStops, busPaths, busPathLengths);
                    }
                    printAllBusPaths(app->numBuses, busPaths, busPathLengths);
                } else {
                    printf("Invalid destination Bus Stop ID.\n");
                }
                break;
            }
            case 6:
                showGraphLayout(app);
                break;
            case 7:
                printf("Exiting the program.\n");
                break;
            default:
                printf("Invalid choice. Please try again.\n");
        }
    } while (choice != 7);


    for (int i = 0; i < app->numBuses; i++) {
        free(busPaths[i]);
    }
    free(busPaths);
    free(busPathLengths);
    free(coveredStops);
    freeBusTransportApp(app);

    return 0;
}
