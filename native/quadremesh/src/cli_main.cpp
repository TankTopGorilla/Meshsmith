#include "batch.h"
#include "common.h"
#include <cstdlib>
#include <cstring>

int nprocs = -1;

int main(int argc, char **argv) {
    std::vector<std::string> args;
    bool extrinsic = true, dominant = false, align_to_boundaries = false;
    bool help = false, deterministic = false;
    int rosy = 4, posy = 4, face_count = -1, vertex_count = -1;
    uint32_t knn_points = 10, smooth_iter = 2;
    Float crease_angle = -1, scale = -1;
    std::string batchOutput;

    try {
        for (int i = 1; i < argc; ++i) {
            if (strcmp("--help", argv[i]) == 0 || strcmp("-h", argv[i]) == 0) {
                help = true;
            } else if (strcmp("--deterministic", argv[i]) == 0 || strcmp("-d", argv[i]) == 0) {
                deterministic = true;
            } else if (strcmp("--intrinsic", argv[i]) == 0 || strcmp("-i", argv[i]) == 0) {
                extrinsic = false;
            } else if (strcmp("--boundaries", argv[i]) == 0 || strcmp("-b", argv[i]) == 0) {
                align_to_boundaries = true;
            } else if (strcmp("--threads", argv[i]) == 0 || strcmp("-t", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing thread count!" << endl; return -1; }
                nprocs = str_to_uint32_t(argv[i]);
            } else if (strcmp("--smooth", argv[i]) == 0 || strcmp("-S", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing smooth argument!" << endl; return -1; }
                smooth_iter = str_to_uint32_t(argv[i]);
            } else if (strcmp("--knn", argv[i]) == 0 || strcmp("-k", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing knn argument!" << endl; return -1; }
                knn_points = str_to_uint32_t(argv[i]);
            } else if (strcmp("--crease", argv[i]) == 0 || strcmp("-c", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing crease argument!" << endl; return -1; }
                crease_angle = str_to_float(argv[i]);
            } else if (strcmp("--rosy", argv[i]) == 0 || strcmp("-r", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing rosy argument!" << endl; return -1; }
                rosy = str_to_int32_t(argv[i]);
            } else if (strcmp("--posy", argv[i]) == 0 || strcmp("-p", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing posy argument!" << endl; return -1; }
                posy = str_to_int32_t(argv[i]);
                if (posy == 6) posy = 3;
            } else if (strcmp("--scale", argv[i]) == 0 || strcmp("-s", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing scale argument!" << endl; return -1; }
                scale = str_to_float(argv[i]);
            } else if (strcmp("--faces", argv[i]) == 0 || strcmp("-f", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing faces argument!" << endl; return -1; }
                face_count = str_to_int32_t(argv[i]);
            } else if (strcmp("--vertices", argv[i]) == 0 || strcmp("-v", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing vertices argument!" << endl; return -1; }
                vertex_count = str_to_int32_t(argv[i]);
            } else if (strcmp("--output", argv[i]) == 0 || strcmp("-o", argv[i]) == 0) {
                if (++i >= argc) { cerr << "Missing output argument!" << endl; return -1; }
                batchOutput = argv[i];
            } else if (strcmp("--dominant", argv[i]) == 0 || strcmp("-D", argv[i]) == 0) {
                dominant = true;
            } else {
                if (strncmp(argv[i], "-", 1) == 0) {
                    cerr << "Invalid argument: \"" << argv[i] << "\"!" << endl;
                    help = true;
                }
                args.push_back(argv[i]);
            }
        }
    } catch (const std::exception &e) {
        cerr << "Error: " << e.what() << endl;
        return -1;
    }

    if (help || batchOutput.empty() || args.size() != 1) {
        cout << "Usage: meshsmith-quadremesh [options] -o <out.obj|out.ply> <in.obj|in.ply>" << endl;
        return help ? 0 : 2;
    }

    tbb::task_scheduler_init init(nprocs == -1 ? tbb::task_scheduler_init::automatic : nprocs);
    try {
        batch_process(args[0], batchOutput, rosy, posy, scale, face_count,
                      vertex_count, crease_angle, extrinsic,
                      align_to_boundaries, smooth_iter, knn_points,
                      !dominant, deterministic);
        return 0;
    } catch (const std::exception &e) {
        cerr << "Caught runtime error: " << e.what() << endl;
        return 1;
    }
}
