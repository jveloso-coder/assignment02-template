#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "assg.h"

/* =====================================================================
 * Settings
 * ===================================================================== */

/* The spec says the setup labels, coordinates and 'done' are all printed by
 * the program, so the parsed input is echoed back. Set to 0 to print only
 * the labels. */
#define ECHO_INPUT 1

/* =====================================================================
 * Node
 * ===================================================================== */

/* Allocates and initialises a node on the heap (f = g + h).
 * Returns NULL if malloc fails. The caller (or a *_free function) must free it. */
Node *create_node(int x, int y, int g, int h, Node *parent) {
    Node *n = malloc(sizeof(Node));
    if (!n) return NULL;
    n->x = x;
    n->y = y;
    n->g = g;
    n->h = h;
    n->f = g + h;
    n->parent = parent;
    return n;
}

/* =====================================================================
 * Min-heap (Open List)
 * Array layout: children of index i are 2i+1 and 2i+2; parent is (i-1)/2.
 * ===================================================================== */

/* Priority comparison with the required tie-breaks: lower f, then lower h,
 * then smaller x, then smaller y. True if a should be extracted before b. */
static bool node_less(const Node *a, const Node *b) {
    if (a->f != b->f) return a->f < b->f;
    if (a->h != b->h) return a->h < b->h;
    if (a->x != b->x) return a->x < b->x;
    return a->y < b->y;
}

/* Sets up an empty heap with a small starting capacity (grows on demand). */
void heap_init(MinHeap *heap) {
    heap->size = 0;
    heap->capacity = 16;
    heap->data = malloc(heap->capacity * sizeof(Node *));
    if (!heap->data) heap->capacity = 0;
}

/* Bubbles the node at `index` up while it beats its parent. */
void heapify_up(MinHeap *heap, int index) {
    while (index > 0) {
        int parent = (index - 1) / 2;
        if (node_less(heap->data[index], heap->data[parent])) {
            Node *t = heap->data[index];
            heap->data[index] = heap->data[parent];
            heap->data[parent] = t;
            index = parent;
        } else {
            break;
        }
    }
}

/* Sinks the node at `index` down, swapping with its better child until
 * neither child beats it. */
void heapify_down(MinHeap *heap, int index) {
    for (;;) {
        int l = 2 * index + 1, r = 2 * index + 2, best = index;
        if (l < heap->size && node_less(heap->data[l], heap->data[best])) best = l;
        if (r < heap->size && node_less(heap->data[r], heap->data[best])) best = r;
        if (best == index) break;
        Node *t = heap->data[index];
        heap->data[index] = heap->data[best];
        heap->data[best] = t;
        index = best;
    }
}

/* Appends the node (doubling capacity if full) and bubbles it up. */
void heap_insert(MinHeap *heap, Node *node) {
    if (heap->size == heap->capacity) {
        int newcap = heap->capacity ? heap->capacity * 2 : 16;
        Node **tmp = realloc(heap->data, newcap * sizeof(Node *));
        if (!tmp) return;
        heap->data = tmp;
        heap->capacity = newcap;
    }
    heap->data[heap->size] = node;
    heap->size++;
    heapify_up(heap, heap->size - 1);
}

/* Removes and returns the best node (the root), or NULL if empty. */
Node *heap_extract_min(MinHeap *heap) {
    if (heap->size == 0) return NULL;
    Node *min = heap->data[0];
    heap->size--;
    if (heap->size > 0) {
        heap->data[0] = heap->data[heap->size];
        heapify_down(heap, 0);
    }
    return min;
}

/* Linear search for (x, y). Returns its heap index or -1 if absent. */
int heap_find(const MinHeap *heap, int x, int y) {
    for (int i = 0; i < heap->size; i++)
        if (heap->data[i]->x == x && heap->data[i]->y == y) return i;
    return -1;
}

bool heap_is_empty(const MinHeap *heap) {
    return heap->size == 0;
}

/* Lowers a node's costs (f recomputed) and restores heap order. Only
 * bubbling up is needed because the priority can only improve. */
void heap_decrease_key(MinHeap *heap, int index, int new_g, int new_h) {
    Node *n = heap->data[index];
    n->g = new_g;
    n->h = new_h;
    n->f = new_g + new_h;
    heapify_up(heap, index);
}

/* Frees every node still in the heap, then the array itself. */
void heap_free(MinHeap *heap) {
    for (int i = 0; i < heap->size; i++) free(heap->data[i]);
    free(heap->data);
    heap->data = NULL;
    heap->size = 0;
    heap->capacity = 0;
}

/* =====================================================================
 * Closed List (dynamic array of Node pointers)
 * ===================================================================== */

void closed_list_init(ClosedList *list) {
    list->size = 0;
    list->capacity = 16;
    list->data = malloc(list->capacity * sizeof(Node *));
    if (!list->data) list->capacity = 0;
}

/* Appends a node, doubling capacity when full. */
void closed_list_add(ClosedList *list, Node *node) {
    if (list->size == list->capacity) {
        int newcap = list->capacity ? list->capacity * 2 : 16;
        Node **tmp = realloc(list->data, newcap * sizeof(Node *));
        if (!tmp) return;
        list->data = tmp;
        list->capacity = newcap;
    }
    list->data[list->size++] = node;
}

bool closed_list_contains(const ClosedList *list, int x, int y) {
    for (int i = 0; i < list->size; i++)
        if (list->data[i]->x == x && list->data[i]->y == y) return true;
    return false;
}

/* Frees every node in the list, then the array itself. */
void closed_list_free(ClosedList *list) {
    for (int i = 0; i < list->size; i++) free(list->data[i]);
    free(list->data);
    list->data = NULL;
    list->size = 0;
    list->capacity = 0;
}

/* =====================================================================
 * Grid
 *
 * The grid is the smallest rectangle covering the start, the end and every
 * wall. Coordinates can be anywhere in the int range, so all grid maths
 * uses long long to avoid overflow. Each cell has one byte of state; the
 * state lets us test "is this a barrier / already closed / already open?"
 * in O(1) instead of scanning the lists.
 * ===================================================================== */

enum { CELL_FREE = 0, CELL_BARRIER, CELL_OPEN, CELL_CLOSED };

typedef struct {
    long long min_x, min_y, max_x, max_y;
    long long width, height;
    unsigned char *cells;   /* width * height bytes, row-major from SW corner */
} Grid;

typedef struct {
    int x, y, w, h;         /* south-west corner, width, height */
} Wall;

static size_t cell_index(const Grid *g, long long x, long long y) {
    return (size_t)((y - g->min_y) * g->width + (x - g->min_x));
}

static bool in_grid(const Grid *g, long long x, long long y) {
    return x >= g->min_x && x <= g->max_x && y >= g->min_y && y <= g->max_y;
}

/* Manhattan distance heuristic: |x1 - x2| + |y1 - y2|. */
static int manhattan(int x1, int y1, int x2, int y2) {
    int dx = x1 > x2 ? x1 - x2 : x2 - x1;
    int dy = y1 > y2 ? y1 - y2 : y2 - y1;
    return dx + dy;
}

/* Reads lines until one has the form "(x, y)". Lines that do not match
 * (e.g. a label such as "End:") are skipped. Returns false at end of input. */
static bool read_point(int *x, int *y) {
    char line[256];
    while (fgets(line, sizeof line, stdin)) {
        if (sscanf(line, " ( %d , %d )", x, y) == 2) return true;
    }
    return false;
}

/* =====================================================================
 * Main: setup phase, A* simulation, final path
 * ===================================================================== */

int main(void) {
    MinHeap open;
    ClosedList closed;
    Grid grid = {0, 0, 0, 0, 0, 0, NULL};
    Wall *walls = NULL;
    int wall_count = 0, wall_cap = 0;
    Node *goal = NULL;
    Node **path = NULL;
    int status = 0;
    int sx, sy, ex, ey;

    heap_init(&open);
    closed_list_init(&closed);

    /* ---------- Setup phase ---------- */
    printf("Start:\n");
    if (!read_point(&sx, &sy)) { status = 1; goto cleanup; }
#if ECHO_INPUT
    printf("(%d, %d)\n", sx, sy);
#endif

    printf("End:\n");
    if (!read_point(&ex, &ey)) { status = 1; goto cleanup; }
#if ECHO_INPUT
    printf("(%d, %d)\n", ex, ey);
#endif

    printf("Walls:\n");
    {
        char line[256];
        while (fgets(line, sizeof line, stdin)) {
            char *p = line;
            while (*p == ' ' || *p == '\t') p++;
            if (strncmp(p, "done", 4) == 0) break;

            Wall w;
            if (sscanf(p, "( %d , %d ) , %d , %d", &w.x, &w.y, &w.w, &w.h) != 4)
                continue;   /* not a wall line: ignore */

            if (wall_count == wall_cap) {
                wall_cap = wall_cap ? wall_cap * 2 : 8;
                Wall *tmp = realloc(walls, wall_cap * sizeof(Wall));
                if (!tmp) { fprintf(stderr, "Out of memory\n"); status = 1; goto cleanup; }
                walls = tmp;
            }
            walls[wall_count++] = w;
#if ECHO_INPUT
            printf("(%d, %d), %d, %d\n", w.x, w.y, w.w, w.h);
#endif
        }
    }
#if ECHO_INPUT
    printf("done\n");
#endif

    /* ---------- Build the grid: bounding box of start, end and walls ---------- */
    grid.min_x = sx < ex ? sx : ex;
    grid.max_x = sx > ex ? sx : ex;
    grid.min_y = sy < ey ? sy : ey;
    grid.max_y = sy > ey ? sy : ey;
    for (int i = 0; i < wall_count; i++) {
        long long right = (long long)walls[i].x + walls[i].w - 1;   /* NE cell */
        long long top = (long long)walls[i].y + walls[i].h - 1;
        if (walls[i].x < grid.min_x) grid.min_x = walls[i].x;
        if (walls[i].y < grid.min_y) grid.min_y = walls[i].y;
        if (right > grid.max_x) grid.max_x = right;
        if (top > grid.max_y) grid.max_y = top;
    }
    grid.width = grid.max_x - grid.min_x + 1;
    grid.height = grid.max_y - grid.min_y + 1;

    printf("SW Corner:\n(%lld, %lld), %lld, %lld\n",
           grid.min_x, grid.min_y, grid.width, grid.height);

    /* The spec guarantees the grid is a reasonable size, so width * height
     * fits in a long long; calloc returns NULL if the memory isn't available. */
    grid.cells = calloc((size_t)(grid.width * grid.height), 1);   /* all CELL_FREE */
    if (!grid.cells) {
        fprintf(stderr, "Out of memory\n");
        status = 1;
        goto cleanup;
    }

    /* Mark each wall's cells as barriers, one row at a time. */
    for (int i = 0; i < wall_count; i++) {
        for (int row = 0; row < walls[i].h; row++) {
            size_t start = cell_index(&grid, walls[i].x, (long long)walls[i].y + row);
            memset(grid.cells + start, CELL_BARRIER, (size_t)walls[i].w);
        }
    }

    /* ---------- A* search ---------- */
    printf("Start Search:\n");

    Node *start = create_node(sx, sy, 0, manhattan(sx, sy, ex, ey), NULL);
    if (!start) { fprintf(stderr, "Out of memory\n"); status = 1; goto cleanup; }
    heap_insert(&open, start);
    grid.cells[cell_index(&grid, sx, sy)] = CELL_OPEN;

    /* Neighbour order required by the spec: left, right, top, bottom
     * (north is +y, east is +x). */
    static const int dx[4] = {-1, 1, 0, 0};
    static const int dy[4] = {0, 0, 1, -1};

    while (!heap_is_empty(&open)) {
        /* One time-step: evaluate the best open node. */
        Node *cur = heap_extract_min(&open);
        closed_list_add(&closed, cur);
        grid.cells[cell_index(&grid, cur->x, cur->y)] = CELL_CLOSED;
        printf("(%d, %d)\n", cur->x, cur->y);

        if (cur->x == ex && cur->y == ey) {
            printf("G\n");
            goal = cur;
            break;
        }

        /* Examine the four neighbours. */
        for (int d = 0; d < 4; d++) {
            long long nx = (long long)cur->x + dx[d];
            long long ny = (long long)cur->y + dy[d];
            if (!in_grid(&grid, nx, ny)) continue;

            size_t ni = cell_index(&grid, nx, ny);
            unsigned char state = grid.cells[ni];
            if (state == CELL_BARRIER || state == CELL_CLOSED) continue;

            int new_g = cur->g + 1;   /* each move costs 1 */

            if (state == CELL_OPEN) {
                /* Already discovered: keep the cheaper route. */
                int pos = heap_find(&open, (int)nx, (int)ny);
                if (pos >= 0 && new_g < open.data[pos]->g) {
                    open.data[pos]->parent = cur;
                    heap_decrease_key(&open, pos, new_g, open.data[pos]->h);
                }
            } else {
                /* Newly discovered node. */
                Node *n = create_node((int)nx, (int)ny, new_g,
                                      manhattan((int)nx, (int)ny, ex, ey), cur);
                if (!n) { fprintf(stderr, "Out of memory\n"); status = 1; goto cleanup; }
                heap_insert(&open, n);
                grid.cells[ni] = CELL_OPEN;
            }
        }

        /* Status for this step: Fail if nothing is left to explore,
         * otherwise Progress. */
        printf(heap_is_empty(&open) ? "F\n" : "P\n");
    }

       if (goal) {
        int len = 0;
        for (Node *n = goal; n; n = n->parent) len++;

        path = malloc(len * sizeof(Node *));
        if (!path) { fprintf(stderr, "Out of memory\n"); status = 1; goto cleanup; }

        int i = len;
        for (Node *n = goal; n; n = n->parent) path[--i] = n;   /* start -> goal */

        printf("Path:\n");
        for (i = 0; i < len; i++)
            printf(i ? " (%d, %d)" : "(%d, %d)", path[i]->x, path[i]->y);
        printf("\n");
    }

cleanup:
    free(path);
    free(grid.cells);
    free(walls);
    heap_free(&open);          /* frees nodes still waiting in the open list */
    closed_list_free(&closed); /* frees all evaluated nodes */
    return status;
}