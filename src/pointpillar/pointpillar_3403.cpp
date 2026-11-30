/*
 * HiSilicon 3403 (SS928V100 SVP-NPU) 推理实现。
 * 适配自远端参考实现 pointpillars_board.c：CPU 体素化/特征 + NPU pfn.om(VFE) +
 * CPU scatter + NPU dense.om(backbone+head) + CPU anchor 解码/旋转 NMS。
 * 复用 pointpillar.hpp 中的 Core / BoundingBox / CoreParameter 接口，
 * 保证与 NVIDIA 版 receiver 调用方完全兼容。
 */
#ifdef USE_HISI_3403

#include "pointpillar.hpp"

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <cmath>
#include <time.h>

#include "svp_acl.h"
#include "svp_acl_mdl.h"
#include "svp_acl_rt.h"

#define CHECK(x) do { int rc=(x); if(rc){fprintf(stderr,"%s: 0x%x\n",#x,rc);exit(1);} } while(0)

#define NX 432
#define NY 496
#define CHUNK 1024
#define MAXV 40000
#define TOPK 4096
#define MAXDET 500
#define PI 3.14159265358979323846

namespace pointpillar {
namespace lidar {

// 3403 下 lidar-voxelization.cu 不参与编译，此处补齐其静态方法定义（供 receiver-inno 调用）。
nvtype::Int3 VoxelizationParameter::compute_grid_size(const nvtype::Float3& max_range, const nvtype::Float3& min_range,
                                                      const nvtype::Float3& voxel_size) {
    nvtype::Int3 size;
    size.x = static_cast<int>(std::round((max_range.x - min_range.x) / voxel_size.x));
    size.y = static_cast<int>(std::round((max_range.y - min_range.y) / voxel_size.y));
    size.z = static_cast<int>(std::round((max_range.z - min_range.z) / voxel_size.z));
    return size;
}

typedef struct { uint32_t id; void *blob; svp_acl_mdl_desc *desc; svp_acl_mdl_dataset *in, *out; size_t ni, no; void **im, **om; size_t *is, *os, *stride; } Model;
typedef struct { float *vox; int *count, *x, *y, *lookup, n; } Pillars;
typedef struct { double x, y; } Pt;
typedef struct { float b[7], score; int label, anchor; } Detection;
typedef struct { float logits[3], reg[7], dir[2], best; int index; } Candidate;

static void *file(const char *name, size_t *size) {
    FILE *f = fopen(name, "rb");
    if (!f) { perror(name); exit(1); }
    fseek(f, 0, SEEK_END); *size = ftell(f); rewind(f);
    void *p = malloc(*size);
    if (!p || fread(p, 1, *size, f) != *size) { perror(name); exit(1); }
    fclose(f);
    return p;
}

static int auxiliary(const char *n) { return !strcmp(n, "task_buf") || !strcmp(n, "work_buf"); }

static Model open_model(const char *name) {
    Model m = {0};
    size_t sz;
    m.blob = file(name, &sz);
    CHECK(svp_acl_mdl_load_from_mem(m.blob, sz, &m.id));
    m.desc = svp_acl_mdl_create_desc();
    CHECK(svp_acl_mdl_get_desc(m.desc, m.id));
    m.ni = svp_acl_mdl_get_num_inputs(m.desc);
    m.no = svp_acl_mdl_get_num_outputs(m.desc);
    m.in = svp_acl_mdl_create_dataset();
    m.out = svp_acl_mdl_create_dataset();
    m.im = (void**)calloc(m.ni, sizeof(void*));
    m.om = (void**)calloc(m.no, sizeof(void*));
    m.is = (size_t*)calloc(m.ni, sizeof(size_t));
    m.os = (size_t*)calloc(m.no, sizeof(size_t));
    m.stride = (size_t*)calloc(m.no, sizeof(size_t));
    for (size_t i = 0; i < m.ni; i++) {
        m.is[i] = svp_acl_mdl_get_input_size_by_index(m.desc, i);
        size_t st = svp_acl_mdl_get_input_default_stride(m.desc, i);
        if (auxiliary(svp_acl_mdl_get_input_name_by_index(m.desc, i)))
            CHECK(svp_acl_rt_malloc(&m.im[i], m.is[i], SVP_ACL_MEM_MALLOC_NORMAL_ONLY));
        else {
            if (i != 0) { fprintf(stderr, "Expected input at index zero\n"); exit(1); }
            CHECK(svp_acl_rt_malloc_cached(&m.im[i], m.is[i], SVP_ACL_MEM_MALLOC_NORMAL_ONLY));
        }
        memset(m.im[i], 0, m.is[i]);
        svp_acl_data_buffer *b = svp_acl_create_data_buffer(m.im[i], m.is[i], st);
        CHECK(svp_acl_mdl_add_dataset_buffer(m.in, b));
    }
    for (size_t i = 0; i < m.no; i++) {
        m.os[i] = svp_acl_mdl_get_output_size_by_index(m.desc, i);
        m.stride[i] = svp_acl_mdl_get_output_default_stride(m.desc, i);
        CHECK(svp_acl_rt_malloc_cached(&m.om[i], m.os[i], SVP_ACL_MEM_MALLOC_NORMAL_ONLY));
        memset(m.om[i], 0, m.os[i]);
        CHECK(svp_acl_rt_mem_flush(m.om[i], m.os[i]));
        svp_acl_data_buffer *b = svp_acl_create_data_buffer(m.om[i], m.os[i], m.stride[i]);
        CHECK(svp_acl_mdl_add_dataset_buffer(m.out, b));
    }
    return m;
}

static double execute(Model *m) {
    CHECK(svp_acl_rt_mem_flush(m->im[0], m->is[0]));
    double t = (double)clock() / CLOCKS_PER_SEC * 1000.0;
    CHECK(svp_acl_mdl_execute(m->id, m->in, m->out));
    double elapsed = ((double)clock() / CLOCKS_PER_SEC * 1000.0) - t;
    for (size_t i = 0; i < m->no; i++) CHECK(svp_acl_rt_mem_invalidate(m->om[i], m->os[i]));
    return elapsed;
}

static void close_model(Model *m) {
    for (size_t i = 0; i < m->ni; i++) {
        svp_acl_destroy_data_buffer(svp_acl_mdl_get_dataset_buffer(m->in, i));
        CHECK(svp_acl_rt_free(m->im[i]));
    }
    for (size_t i = 0; i < m->no; i++) {
        svp_acl_destroy_data_buffer(svp_acl_mdl_get_dataset_buffer(m->out, i));
        CHECK(svp_acl_rt_free(m->om[i]));
    }
    svp_acl_mdl_destroy_dataset(m->in);
    svp_acl_mdl_destroy_dataset(m->out);
    svp_acl_mdl_destroy_desc(m->desc);
    CHECK(svp_acl_mdl_unload(m->id));
    free(m->blob); free(m->im); free(m->om); free(m->is); free(m->os); free(m->stride);
    memset(m, 0, sizeof(*m));
}

static Pillars new_pillars(void) {
    Pillars p = {0};
    p.vox = (float*)calloc(MAXV * 32 * 4, sizeof(float));
    p.count = (int*)calloc(MAXV, sizeof(int));
    p.x = (int*)malloc(MAXV * sizeof(int));
    p.y = (int*)malloc(MAXV * sizeof(int));
    p.lookup = (int*)malloc(NX * NY * sizeof(int));
    return p;
}

static void free_pillars(Pillars *p) {
    free(p->vox); free(p->count); free(p->x); free(p->y); free(p->lookup);
    memset(p, 0, sizeof(*p));
}

static void voxelize(Pillars *p, const float *points, size_t n) {
    memset(p->lookup, 255, NX * NY * sizeof(int));
    memset(p->count, 0, MAXV * sizeof(int));
    p->n = 0;
    for (size_t i = 0; i < n; i++) {
        const float *q = points + i * 4;
        if (!isfinite(q[0]) || !isfinite(q[1]) || !isfinite(q[2])) continue;
        int x = (int)floorf(q[0] / .16f);
        int y = (int)floorf((q[1] + 39.68f) / .16f);
        int z = (int)floorf((q[2] + 3.f) / 4.f);
        if (x < 0 || x >= NX || y < 0 || y >= NY || z != 0) continue;
        int index = y * NX + x;
        int v = p->lookup[index];
        if (v < 0) {
            if (p->n == MAXV) continue;
            v = p->lookup[index] = p->n++;
            p->x[v] = x; p->y[v] = y;
            memset(p->vox + v * 128, 0, 128 * sizeof(float));
        }
        int j = p->count[v];
        if (j < 32) {
            memcpy(p->vox + v * 128 + j * 4, q, 4 * sizeof(float));
            p->count[v]++;
        }
    }
}

static void fill_features(Pillars *p, int first, float *input) {
    memset(input, 0, 10 * CHUNK * 32 * sizeof(float));
    int end = first + CHUNK;
    if (end > p->n) end = p->n;
    for (int v = first; v < end; v++) {
        int n = p->count[v], k = v - first;
        float mean[3] = {0};
        const float *q = p->vox + v * 128;
        for (int j = 0; j < n; j++) for (int c = 0; c < 3; c++) mean[c] += q[j * 4 + c];
        for (int c = 0; c < 3; c++) mean[c] /= n;
        float cx = p->x[v] * .16f + .08f, cy = p->y[v] * .16f - 39.60f;
        for (int j = 0; j < n; j++) {
            float f[10] = {q[j*4], q[j*4+1], q[j*4+2], q[j*4+3],
                           q[j*4]-mean[0], q[j*4+1]-mean[1], q[j*4+2]-mean[2],
                           q[j*4]-cx, q[j*4+1]-cy, q[j*4+2]+1.f};
            for (int c = 0; c < 10; c++) input[(c * CHUNK + k) * 32 + j] = f[c];
        }
    }
}

static double cross(Pt a, Pt b, Pt c) { return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x); }

static void corners(const float *b, Pt *p) {
    double w = b[3] / 2., l = b[4] / 2., c = cos(b[6]), s = sin(b[6]);
    double x[4] = {-w, w, w, -w}, y[4] = {-l, -l, l, l};
    for (int i = 0; i < 4; i++) {
        p[i].x = b[0] + c * x[i] - s * y[i];
        p[i].y = b[1] + s * x[i] + c * y[i];
    }
}

static double area(Pt *p, int n) {
    double a = 0;
    for (int i = 0; i < n; i++) { int j = (i + 1) % n; a += p[i].x * p[j].y - p[i].y * p[j].x; }
    return fabs(a) / 2.;
}

static double iou(const float *a, const float *b) {
    Pt poly[24], tmp[24], clip[4];
    corners(a, poly); corners(b, clip);
    int n = 4;
    for (int k = 0; k < 4 && n; k++) {
        int nn = 0;
        Pt u = clip[k], v = clip[(k + 1) % 4];
        for (int i = 0; i < n; i++) {
            Pt cur = poly[i], prev = poly[(i + n - 1) % n];
            double dc = cross(u, v, cur), dp = cross(u, v, prev);
            if ((dc >= 0) != (dp >= 0)) {
                double f = dp / (dp - dc);
                tmp[nn++] = (Pt){prev.x + f * (cur.x - prev.x), prev.y + f * (cur.y - prev.y)};
            }
            if (dc >= 0) tmp[nn++] = cur;
        }
        n = nn;
        memcpy(poly, tmp, n * sizeof(Pt));
    }
    double inter = area(poly, n);
    return inter / (a[3] * a[4] + b[3] * b[4] - inter + 1e-8);
}

static size_t output_index(Model *m, const char *name) {
    for (size_t i = 0; i < m->no; i++)
        if (!strcmp(svp_acl_mdl_get_output_name_by_index(m->desc, i), name)) return i;
    fprintf(stderr, "Missing model output %s\n", name);
    exit(1);
}

static int candidatecmp(const void *a, const void *b) {
    const Candidate *x = (const Candidate*)a, *y = (const Candidate*)b;
    if (x->best != y->best) return (y->best > x->best) - (y->best < x->best);
    return (x->index > y->index) - (x->index < y->index);
}

static int postprocess(Model *m, Detection *dets) {
    const size_t rows = 248, cols = 216;
    size_t ci = output_index(m, "cls"), ri = output_index(m, "reg"), di = output_index(m, "dir");
    float *cl = (float*)m->om[ci], *rg = (float*)m->om[ri], *dr = (float*)m->om[di];
    Candidate *top = (Candidate*)malloc(rows * cols * 6 * sizeof(Candidate));
    int nt = 0;
    for (int y = 0; y < 248; y++) for (int x = 0; x < 216; x++) for (int a = 0; a < 6; a++) {
        float logits[3];
        for (int c = 0; c < 3; c++)
            logits[c] = cl[(a * 3 + c) * 248 * (m->stride[ci] / 4) + y * (m->stride[ci] / 4) + x];
        float best = fmaxf(logits[0], fmaxf(logits[1], logits[2]));
        if (best < logf(.1f / .9f)) continue;
        Candidate *q = &top[nt++];
        q->best = best; q->index = (y * 216 + x) * 6 + a;
        memcpy(q->logits, logits, sizeof(logits));
        for (int c = 0; c < 7; c++)
            q->reg[c] = rg[(a * 7 + c) * 248 * (m->stride[ri] / 4) + y * (m->stride[ri] / 4) + x];
        for (int c = 0; c < 2; c++)
            q->dir[c] = dr[(a * 2 + c) * 248 * (m->stride[di] / 4) + y * (m->stride[di] / 4) + x];
    }
    qsort(top, nt, sizeof(Candidate), candidatecmp);
    if (nt > TOPK) nt = TOPK;
    Detection *cand = (Detection*)malloc(TOPK * sizeof(Detection));
    const float sizes[3][3] = {{3.9f, 1.6f, 1.56f}, {.8f, .6f, 1.73f}, {1.76f, .6f, 1.73f}};
    for (int i = 0; i < nt; i++) {
        Candidate *q = &top[i];
        int a = q->index % 6, category = a / 2, cell = q->index / 6;
        const float *as = sizes[category];
        Detection *d = &cand[i];
        float *b = d->b, diag = hypotf(as[0], as[1]);
        b[0] = q->reg[0] * diag + (cell % 216) * (69.12f / 215.f);
        b[1] = q->reg[1] * diag - 39.68f + (cell / 216) * (79.36f / 247.f);
        b[2] = q->reg[2] * as[2] + (category == 0 ? -1.78f : -.6f) + as[2] / 2;
        for (int c = 0; c < 3; c++) b[c + 3] = as[c] * expf(q->reg[c + 3]);
        float raw = q->reg[6] + (a % 2 ? 1.57f : 0.f);
        int dir = q->dir[1] > q->dir[0];
        b[6] = (raw - .78539f) - floor((raw - .78539f) / PI) * PI + .78539f + dir * PI;
        d->label = 0;
        for (int c = 1; c < 3; c++) if (q->logits[c] > q->logits[d->label]) d->label = c;
        d->score = 1.f / (1.f + expf(-q->best));
        d->anchor = q->index;
    }
    int nd = 0;
    for (int i = 0; i < nt && nd < MAXDET; i++) {
        int okay = 1;
        for (int j = 0; j < nd; j++) if (iou(cand[i].b, dets[j].b) > .01) { okay = 0; break; }
        if (okay) dets[nd++] = cand[i];
    }
    free(top); free(cand);
    return nd;
}

class CoreImplement3403 : public Core {
public:
    virtual ~CoreImplement3403() {
        close_model(&dense_);
        close_model(&pfn_);
        free_pillars(&pillars_);
        svp_acl_rt_reset_device(0);
        svp_acl_finalize();
        printf("CoreImplement3403 destroyed.\n");
    }

    bool init(const CoreParameter &param) {
        CHECK(svp_acl_init(NULL));
        CHECK(svp_acl_rt_set_device(0));
        if (param.lidar_model_3403.size() < 2) {
            fprintf(stderr, "lidar_model_3403 requires [pfn.om, dense.om]\n");
            return false;
        }
        pfn_ = open_model(param.lidar_model_3403[0].c_str());
        dense_ = open_model(param.lidar_model_3403[1].c_str());
        pillars_ = new_pillars();
        if (pfn_.is[0] != 10 * CHUNK * 32 * 4 || dense_.is[0] != 64 * NX * NY * 4 ||
            pfn_.no != 1 || dense_.no != 3) {
            fprintf(stderr, "Unexpected model layouts\n");
            return false;
        }
        return true;
    }

    virtual std::vector<BoundingBox> forward(const float *lidar_points, int num_points, void *stream) override {
        (void)stream;  // 3403 无 CUDA 流
        Detection dets[MAXDET];
        int nd = run(lidar_points, (size_t)num_points, dets);
        std::vector<BoundingBox> res;
        res.reserve(nd);
        for (int i = 0; i < nd; i++) {
            const Detection &d = dets[i];
            res.emplace_back(d.b[0], d.b[1], d.b[2], d.b[3], d.b[4], d.b[5], d.b[6], d.label, d.score);
        }
        return res;
    }

    virtual void print() override {
        printf("CoreImplement3403: dense.om inputs=%zu outputs=%zu, pfn.om inputs=%zu outputs=%zu\n",
               dense_.ni, dense_.no, pfn_.ni, pfn_.no);
    }

    virtual void set_timer(bool enable) override { enable_timer_ = enable; }

private:
    int run(const float *pts, size_t np, Detection *dets) {
        voxelize(&pillars_, pts, np);
        memset(dense_.im[0], 0, dense_.is[0]);
        for (int first = 0; first < pillars_.n; first += CHUNK) {
            fill_features(&pillars_, first, (float*)pfn_.im[0]);
            execute(&pfn_);
            int count = pillars_.n - first;
            if (count > CHUNK) count = CHUNK;
            float *pf = (float*)pfn_.om[0];
            float *bev = (float*)dense_.im[0];
            size_t st = pfn_.stride[0] / 4;
            for (int c = 0; c < 64; c++)
                for (int j = 0; j < count; j++)
                    bev[c * NX * NY + pillars_.y[first + j] * NX + pillars_.x[first + j]] =
                        pf[(c * CHUNK + j) * st];
        }
        execute(&dense_);
        return postprocess(&dense_, dets);
    }

    Model dense_;
    Model pfn_;
    Pillars pillars_;
    bool enable_timer_ = false;
};

std::shared_ptr<Core> create_core(const CoreParameter &param) {
    std::shared_ptr<CoreImplement3403> instance(new CoreImplement3403());
    if (!instance->init(param)) {
        instance.reset();
    }
    return instance;
}

};  // namespace lidar
};  // namespace pointpillar

#endif  // USE_HISI_3403