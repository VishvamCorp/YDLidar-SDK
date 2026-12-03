/**
 * @file replay_main.cpp
 * @brief ydlidar_replay: plays a YDLRAW1 recording through CYdLidar and prints golden text.
 *
 * Usage: ydlidar_replay <recording.ydlr> <seconds> [--golden <out>] [--points <csv>] [--log]
 *                       [--no-fixed] [--fixed-size <cells>] [--grids <cells,cells,...>]
 *
 * --no-fixed     LidarPropFixedResolution off: every point of the revolution is handed out.
 * --fixed-size   LidarPropFixedSize: constant cell count, every point kept (default 0: measured, trimmed).
 * --grids        evaluate each scan on the node's LaserScan grid with these cell counts and report
 *                lost points, empty bins, AMCL beams and the CPU of building the grid.
 */
#include <cstdlib>
#include <format>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include <chrono>
#include <filesystem>
#include <thread>

#include "PtyLidar.h"
#include "Recording.h"
#include "Replay.h"

namespace {

void printReport(const ydlidar::test::ReplayResult &result) {
    const auto &cpu = result.cpu;

    if (cpu.wallS > 0.0) {
        const double driver = cpu.processS - cpu.feederS - cpu.binningS;
        std::cerr << std::format(
            "cpu over {:.1f} s: process {:.3f} s ({:.2f} % of a core), fake lidar {:.3f} s, driver {:.3f} s ({:.2f} %), "
            "of it doProcessSimple {:.3f} s ({:.1f} us/scan), grids {:.3f} s\n",
            cpu.wallS, cpu.processS, 100.0 * cpu.processS / cpu.wallS, cpu.feederS, driver, 100.0 * driver / cpu.wallS,
            cpu.doProcessS, result.scans.empty() ? 0.0 : 1e6 * cpu.doProcessS / static_cast<double>(result.scans.size()),
            cpu.binningS);
    }

    if (!result.grids.empty()) {
        std::cerr << "cells bins | per scan: valid overwritten empty_bins | AMCL beams valid | grid us/scan"
                     " | cell - point angle, deg: round mean/|mean|, ceil mean/|mean|\n";
    }

    for (const auto &g : result.grids) {
        const double n = g.scans > 0 ? static_cast<double>(g.scans) : 1.0;
        const double v   = g.validPoints > 0 ? static_cast<double>(g.validPoints) : 1.0;
        const double deg = 180.0 / 3.14159265358979323846;
        std::cerr << std::format("{:5} {:4} | {:6.1f} {:6.2f} {:6.1f} | {:5.1f} {:5.1f} | {:6.2f} | {:+.3f}/{:.3f}, {:+.3f}/{:.3f}\n",
                                 g.cells, g.bins, static_cast<double>(g.validPoints) / n, static_cast<double>(g.overwritten) / n,
                                 static_cast<double>(g.emptyBins) / n, static_cast<double>(g.amclBeams) / n,
                                 static_cast<double>(g.amclValidBeams) / n, static_cast<double>(g.binningCpuNs) / n / 1e3,
                                 g.errorRoundRad / v * deg, g.absErrorRoundRad / v * deg, g.errorCeilRad / v * deg,
                                 g.absErrorCeilRad / v * deg);
    }
}

}  // namespace

/**
 * @brief --serve: only the fake lidar. Prints the port and plays the recording every time the port is
 *        opened (by the ROS node, for example), from the start, until the process is stopped.
 */
int serve(const std::filesystem::path &path) {
    const ydlidar::test::Recording recording(path);
    ydlidar::test::PtyLidar        pty(recording);
    pty.start();
    std::cout << pty.portPath() << std::endl;
    std::size_t opens = 0;

    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        if (pty.opensSeen() != opens) {
            opens = pty.opensSeen();
            std::cerr << "open " << opens << ", " << pty.bytesSent() << " bytes served so far" << std::endl;
        }
    }
}

int main(int argc, char **argv) {
    if (argc == 3 && std::string(argv[1]) == "--serve") {
        return serve(argv[2]);
    }

    if (argc < 3) {
        std::cerr << "Usage: " << argv[0]
                  << " <recording.ydlr> <seconds> [--golden <out>] [--points <csv>] [--log] [--no-fixed] [--fixed-size n] [--grids a,b,...]\n"
                  << "       " << argv[0] << " --serve <recording.ydlr>   (fake lidar on a pty for the ROS node, until stopped)\n";
        return 2;
    }

    ydlidar::test::ReplayOptions options;
    options.recording = argv[1];
    options.seconds   = std::stod(argv[2]);

    std::string goldenPath;
    bool        printLog = false;

    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];

        if (arg == "--golden" && i + 1 < argc) {
            goldenPath = argv[++i];
        } else if (arg == "--points" && i + 1 < argc) {
            options.pointsCsv = argv[++i];
        } else if (arg == "--log") {
            printLog = true;
        } else if (arg == "--no-fixed") {
            options.fixedResolution = false;
        } else if (arg == "--fixed-size" && i + 1 < argc) {
            options.fixedSize = std::stoi(argv[++i]);
        } else if (arg == "--grids" && i + 1 < argc) {
            std::istringstream list(argv[++i]);
            std::string        cells;

            while (std::getline(list, cells, ',')) {
                options.grids.push_back(std::stoi(cells));
            }
        } else {
            std::cerr << "Unknown argument " << arg << "\n";
            return 2;
        }
    }

    const auto result = ydlidar::test::runReplay(options);

    if (printLog) {
        for (const auto &line : result.log) {
            std::cerr << line << "\n";
        }
    }

    std::cerr << "initialized " << result.initialized << " turnedOn " << result.turnedOn << " fixed_size " << result.fixedSize
              << " scans " << result.scans.size() << " bytes_sent " << result.bytesSent << " command_bytes "
              << result.commandBytes << "\n";
    printReport(result);

    const std::string source = options.recording.filename().string() + " " + argv[2] + " s, Restocking X2 profile" +
                               (options.fixedResolution ? "" : ", fixed resolution off") +
                               (options.fixedSize > 0 ? ", fixed_size " + std::to_string(options.fixedSize) : "");

    if (goldenPath.empty()) {
        if (options.grids.empty()) {
            ydlidar::test::writeGolden(std::cout, result, source);
        }
    } else {
        std::ofstream out(goldenPath);
        ydlidar::test::writeGolden(out, result, source);
    }

    return result.turnedOn ? EXIT_SUCCESS : EXIT_FAILURE;
}
