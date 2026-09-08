#include "rectangular_cartogram_gui.h"
#include "rectangular_cartogram_gui.h"

#include <QApplication>
#include <QDockWidget>
#include <QVBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QMessageBox>
#include <QFileDialog>
#include <QTimer>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "library/regular_edge_labeling.h"
#include <cartocrow/renderer/ipe_renderer.h>
#include <cartocrow/renderer/svg_renderer.h>
#include <cartocrow/reader/region_map_reader.h>

using json = nlohmann::json;

namespace {

struct SweepSample {
    double width;
    double height;
    char squishAxis;
    int squishPercent;
    int signedSquishPercent;
};

struct SweepRunConfig {
    bool adaptiveLayout;
    MergeHeuristic heuristic;
    std::string runLabel;
    std::string variantLabel;
    std::string heuristicLabel;
};

std::string mergeHeuristicName(MergeHeuristic heuristic) {
    switch (heuristic) {
        case MIN_EDGE:
            return "min-edge";
        case MIN_WEIGHT:
            return "min-weight";
        case MIN_EDGE_MIN_WEIGHT:
            return "min-edge-min-weight";
        case MIN_MAX_PATH:
            return "min-max-path";
        default:
            return "unknown";
    }
}

std::vector<SweepSample> sweepSamples() {
    constexpr double baseSize = 100.0;
    constexpr int maxSquishPercent = 70;

    std::vector<SweepSample> samples;
    samples.reserve(2 * maxSquishPercent + 1);

    for (int squishPercent = maxSquishPercent; squishPercent >= 1; --squishPercent) {
        const double preservedFraction = 1.0 - static_cast<double>(squishPercent) / 100.0;
        samples.push_back({
            baseSize * preservedFraction,
            baseSize / preservedFraction,
            'x',
            squishPercent,
            -squishPercent,
        });
    }

    samples.push_back({
        baseSize,
        baseSize,
        'n',
        0,
        0,
    });

    for (int squishPercent = 1; squishPercent <= maxSquishPercent; ++squishPercent) {
        const double preservedFraction = 1.0 - static_cast<double>(squishPercent) / 100.0;
        samples.push_back({
            baseSize / preservedFraction,
            baseSize * preservedFraction,
            'y',
            squishPercent,
            squishPercent,
        });
    }

    return samples;
}

std::vector<SweepRunConfig> sweepRunConfigs() {
    return {
        {false, MIN_EDGE, "adaptive-off", "non-adaptive", "none"},
        {true, MIN_EDGE, "adaptive-on-min-edge", "adaptive-layout-guide", mergeHeuristicName(MIN_EDGE)},
        {true, MIN_WEIGHT, "adaptive-on-min-weight", "adaptive-layout-guide", mergeHeuristicName(MIN_WEIGHT)},
        {true, MIN_EDGE_MIN_WEIGHT, "adaptive-on-min-edge-min-weight", "adaptive-layout-guide", mergeHeuristicName(MIN_EDGE_MIN_WEIGHT)},
        {true, MIN_MAX_PATH, "adaptive-on-min-max-path", "adaptive-layout-guide", mergeHeuristicName(MIN_MAX_PATH)},
    };
}

BoundingBox regionMapBoundingBox(const RegionMap &regionMap) {
    BoundingBox result{};
    bool hasBounds = false;

    for (const auto &[label, region] : regionMap) {
        if (label.empty()) continue;
        const auto bbox = boundingBox(region.shape);
        if (!hasBounds) {
            result.left = bbox.xmin();
            result.right = bbox.xmax();
            result.bottom = bbox.ymin();
            result.top = bbox.ymax();
            hasBounds = true;
            continue;
        }

        result.left = std::min(result.left, bbox.xmin());
        result.right = std::max(result.right, bbox.xmax());
        result.bottom = std::min(result.bottom, bbox.ymin());
        result.top = std::max(result.top, bbox.ymax());
    }

    return result;
}

std::shared_ptr<RegularEdgeLabeling> makeSweepREL(
    const std::shared_ptr<RegularEdgeLabeling> &sourceRel,
    bool adaptiveLayout,
    MergeHeuristic heuristic,
    double thresholdRelaxation,
    double width,
    double height) {
    auto runRel = std::make_shared<RegularEdgeLabeling>(*sourceRel);
    runRel->enableAdaptiveLayout(adaptiveLayout);
    runRel->setThreshHoldRelaxation(thresholdRelaxation);
    runRel->setMergeHeuristic(heuristic);
    runRel->setBoundingBox(BoundingBox{0, width, -height, 0});
    return runRel;
}

void applyDorlingSettings(DorlingCartogram &cartogram,
                          const QSpinBox *forceIterSpinBox,
                          const QSpinBox *separationIterationsSpinBox,
                          const QDoubleSpinBox *areaFractionSpinBox,
                          const QDoubleSpinBox *adjacencyForceSpinBox,
                          const QDoubleSpinBox *maxAdjacencyForceSpinBox,
                          const QDoubleSpinBox *relDirectionalForceSpinBox,
                          const QDoubleSpinBox *overlapForceSpinBox,
                          const QDoubleSpinBox *anchorForceSpinBox,
                          const QDoubleSpinBox *adjacencyPaddingSpinBox,
                          const QDoubleSpinBox *boundaryPaddingSpinBox,
                          const QCheckBox *useMapCentroidInitializationCheckBox,
                          const QComboBox *adaptiveInitializationModeComboBox);

DorlingCartogram makeSweepDorling(
    const std::shared_ptr<RegularEdgeLabeling> &sourceRel,
    const SweepRunConfig &config,
    double thresholdRelaxation,
    double width,
    double height,
    const RegionCentroidMap &regionCentroids,
    const BoundingBox &regionMapBoundingBox,
    const QSpinBox *forceIterSpinBox,
    const QSpinBox *separationIterationsSpinBox,
    const QDoubleSpinBox *areaFractionSpinBox,
    const QDoubleSpinBox *adjacencyForceSpinBox,
    const QDoubleSpinBox *maxAdjacencyForceSpinBox,
    const QDoubleSpinBox *relDirectionalForceSpinBox,
    const QDoubleSpinBox *overlapForceSpinBox,
    const QDoubleSpinBox *anchorForceSpinBox,
    const QDoubleSpinBox *adjacencyPaddingSpinBox,
    const QDoubleSpinBox *boundaryPaddingSpinBox,
    const QCheckBox *useMapCentroidInitializationCheckBox,
    const QComboBox *adaptiveInitializationModeComboBox) {
    auto dorlingRel = std::make_shared<RegularEdgeLabeling>(*sourceRel);
    dorlingRel->setUseCircularRegionSizes(true);
    auto runRel = makeSweepREL(
        dorlingRel,
        config.adaptiveLayout,
        config.heuristic,
        thresholdRelaxation,
        width,
        height);

    DorlingCartogram runDorling;
    applyDorlingSettings(runDorling,
                         forceIterSpinBox,
                         separationIterationsSpinBox,
                         areaFractionSpinBox,
                         adjacencyForceSpinBox,
                         maxAdjacencyForceSpinBox,
                         relDirectionalForceSpinBox,
                         overlapForceSpinBox,
                         anchorForceSpinBox,
                         adjacencyPaddingSpinBox,
                         boundaryPaddingSpinBox,
                         useMapCentroidInitializationCheckBox,
                         adaptiveInitializationModeComboBox);
    runDorling.setSourceMapCentroids(regionCentroids, regionMapBoundingBox);
    runDorling.setFromREL(*runRel);
    return runDorling;
}

void applyDorlingSettings(DorlingCartogram &cartogram,
                          const QSpinBox *forceIterSpinBox,
                          const QSpinBox *separationIterationsSpinBox,
                          const QDoubleSpinBox *areaFractionSpinBox,
                          const QDoubleSpinBox *adjacencyForceSpinBox,
                          const QDoubleSpinBox *maxAdjacencyForceSpinBox,
                          const QDoubleSpinBox *relDirectionalForceSpinBox,
                          const QDoubleSpinBox *overlapForceSpinBox,
                          const QDoubleSpinBox *anchorForceSpinBox,
                          const QDoubleSpinBox *adjacencyPaddingSpinBox,
                          const QDoubleSpinBox *boundaryPaddingSpinBox,
                          const QCheckBox *useMapCentroidInitializationCheckBox,
                          const QComboBox *adaptiveInitializationModeComboBox) {
    if (!forceIterSpinBox || !separationIterationsSpinBox || !areaFractionSpinBox || !adjacencyForceSpinBox || !maxAdjacencyForceSpinBox || !relDirectionalForceSpinBox || !overlapForceSpinBox ||
        !anchorForceSpinBox || !adjacencyPaddingSpinBox || !boundaryPaddingSpinBox ||
        !useMapCentroidInitializationCheckBox || !adaptiveInitializationModeComboBox) {
        return;
    }

    cartogram.forceIterationCount = forceIterSpinBox->value();
    cartogram.separationIterationsPerAttraction = separationIterationsSpinBox->value();
    cartogram.targetAreaFraction = areaFractionSpinBox->value();
    cartogram.adjacencyForce = adjacencyForceSpinBox->value();
    cartogram.maxAdjacencyForce = maxAdjacencyForceSpinBox->value();
    cartogram.relDirectionalForce = relDirectionalForceSpinBox->value();
    cartogram.overlapForce = overlapForceSpinBox->value();
    cartogram.anchorForce = anchorForceSpinBox->value();
    cartogram.adjacencyPadding = adjacencyPaddingSpinBox->value();
    cartogram.boundaryPadding = boundaryPaddingSpinBox->value();
    cartogram.setInitializationFromMapCentroids(useMapCentroidInitializationCheckBox->isChecked());
    cartogram.setAdaptiveInitializationMode(static_cast<AdaptiveDorlingInitializationMode>(
        adaptiveInitializationModeComboBox->currentData().toInt()));
}

}

std::string RectangularCartogramDemo::mergeHeuristicLabel(MergeHeuristic heuristic) {
    return mergeHeuristicName(heuristic);
}

void RectangularCartogramDemo::exportCartogramIpeBatch() {
    if (!m_relPtr) {
        QMessageBox::information(this, tr("Export cartogram Ipe batch"), tr("Load a REL first."));
        return;
    }
    const QString directory = QFileDialog::getExistingDirectory(this, tr("Choose Ipe batch output directory"));
    if (directory.isEmpty()) return;

    std::filesystem::path outputDirectory;
    int exported = 0;
    try {
        // Keep repeated exports together without overwriting earlier batches.
        const std::filesystem::path parent(directory.toStdString());
        for (int suffix = 1; ; ++suffix) {
            outputDirectory = parent / (suffix == 1 ? "cartogram-ipe-exports"
                : "cartogram-ipe-exports-" + std::to_string(suffix));
            if (std::filesystem::create_directory(outputDirectory)) break;
        }

        const std::vector<std::pair<int, int>> sizes = {
            {100, 100}, {125, 80}, {200, 50}, {333, 30},
            {80, 125}, {50, 200}, {30, 333}
        };
        auto sourceRel = std::make_shared<RegularEdgeLabeling>(*m_relPtr);
        sourceRel->setUseCircularRegionSizes(false);
        for (const auto heuristic : {MIN_MAX_PATH, MIN_EDGE_MIN_WEIGHT}) {
            for (const auto &[width, height] : sizes) {
                for (const bool demers : {true, false}) {
                    auto runRel = makeSweepREL(sourceRel, true, heuristic,
                        m_threshHoldRelaxation->value(), width, height);
                    if (!runRel->isValidREL()) {
                        throw std::runtime_error("Invalid REL for " + mergeHeuristicName(heuristic)
                            + " at " + std::to_string(width) + "x" + std::to_string(height));
                    }

                    cartocrow::renderer::IpeRenderer renderer;
                    std::shared_ptr<RectangularDual> dual;
                    std::shared_ptr<DemersCartogram> demersCartogram;
                    if (demers) {
                        demersCartogram = std::make_shared<DemersCartogram>();
                        demersCartogram->setFromREL(*runRel);
                        auto painting = std::make_shared<DemersPainting>(demersCartogram, runRel);
                        painting->drawLabels(m_drawLabels->isChecked());
                        renderer.addPainting(painting, "Demers Cartogram");
                    } else {
                        dual = std::make_shared<RectangularDual>(runRel);
                        dual->setFromREL();
                        RectangularCartogramPainting::Options options;
                        options.drawLabels = m_drawLabels->isChecked();
                        options.drawLinearOrders = m_showLinearOrders->isChecked();
                        renderer.addPainting(std::make_shared<RectangularCartogramPainting>(dual, runRel, options),
                            "Rectangular Cartogram");
                    }
                    if (m_showREL->isChecked()) {
                        auto painting = std::make_shared<RELPainting>(runRel, dual, demersCartogram);
                        painting->drawRel(true);
                        renderer.addPainting(painting, "REL");
                    }
                    const std::string filename = std::string(demers ? "demers_" : "rectangular_")
                        + mergeHeuristicName(heuristic) + "_" + std::to_string(width)
                        + "x" + std::to_string(height) + ".ipe";
                    const auto path = outputDirectory / filename;
                    renderer.save(path);
                    if (!std::filesystem::exists(path) || std::filesystem::file_size(path) == 0) {
                        throw std::runtime_error("Failed to save " + path.string());
                    }
                    ++exported;
                }
            }
        }
    } catch (const std::exception &error) {
        QMessageBox::warning(this, tr("Ipe batch export failed"),
            tr("Exported %1 files to %2 before an error:\n%3")
                .arg(exported).arg(QString::fromStdString(outputDirectory.string()))
                .arg(QString::fromUtf8(error.what())));
        return;
    }
    QMessageBox::information(this, tr("Ipe batch export complete"),
        tr("Exported %1 Ipe files to:\n%2").arg(exported)
            .arg(QString::fromStdString(outputDirectory.string())));
}

void RectangularCartogramDemo::exportAspectRatioDeviationSweep() const {
    if (!m_relPtr) {
        std::cerr << "Load a REL before exporting aspect ratio deviations." << std::endl;
        return;
    }

    const double frameWidth = m_frameSizeX->value();
    const double frameHeight = m_frameSizeY->value();
    const double area = frameWidth * frameHeight;
    if (frameWidth <= 0.0 || frameHeight <= 0.0 || area <= 0.0) {
        std::cerr << "Frame size must be positive for aspect ratio export." << std::endl;
        return;
    }

    std::filesystem::create_directories("data");
    const QString defaultPath = QString::fromStdString((std::filesystem::path("data") / "aspect_ratio_deviation_sweep.csv").string());
    const QString selectedPath = QFileDialog::getSaveFileName(
        const_cast<RectangularCartogramDemo*>(this),
        tr("Save aspect ratio deviation sweep"),
        defaultPath,
        tr("CSV files (*.csv);;All files (*)"));
    if (selectedPath.isEmpty()) return;

    std::ofstream out(selectedPath.toStdString());
    if (!out) {
        std::cerr << "Failed to open output file " << selectedPath.toStdString() << std::endl;
        return;
    }

    const auto samples = sweepSamples();

    const auto runConfigs = sweepRunConfigs();

    out << std::fixed << std::setprecision(8);
    out << "run,adaptive_layout,merge_heuristic,sample_index,container_aspect_ratio,log_container_aspect_ratio,container_width,container_height,squish_axis,squish_percent,signed_squish_percent,average_aspect_ratio_deviation\n";

    for (const auto &config : runConfigs) {
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const double width = samples[i].width;
            const double height = samples[i].height;
            const double aspectRatio = width / height;
            const double logAspectRatio = std::log(aspectRatio);

            auto runRel = makeSweepREL(
                m_relPtr,
                config.adaptiveLayout,
                config.heuristic,
                m_threshHoldRelaxation->value(),
                width,
                height);

            if (!runRel->isValidREL()) {
                out << config.runLabel << ','
                    << (config.adaptiveLayout ? "true" : "false") << ','
                    << (config.adaptiveLayout ? config.heuristicLabel : "n/a") << ','
                    << i << ','
                    << aspectRatio << ','
                    << logAspectRatio << ','
                    << width << ','
                    << height << ','
                    << samples[i].squishAxis << ','
                    << samples[i].squishPercent << ','
                    << samples[i].signedSquishPercent << ','
                    << "nan\n";
                continue;
            }

            auto dual = std::make_shared<RectangularDual>(runRel);
            dual->setFromREL();

            out << config.runLabel << ','
                << (config.adaptiveLayout ? "true" : "false") << ','
                << (config.adaptiveLayout ? config.heuristicLabel : "n/a") << ','
                << i << ','
                << aspectRatio << ','
                << logAspectRatio << ','
                << width << ','
                << height << ','
                << samples[i].squishAxis << ','
                << samples[i].squishPercent << ','
                << samples[i].signedSquishPercent << ','
                << dual->averageAspectRatioDeviation() << '\n';
        }
    }

    std::cout << "Aspect ratio sweep written to " << selectedPath.toStdString() << std::endl;
}

void RectangularCartogramDemo::exportDemersAreaRatioSweep() const {
    if (!m_relPtr) {
        std::cerr << "Load a REL before exporting Demers area ratios." << std::endl;
        return;
    }

    const double frameWidth = m_frameSizeX->value();
    const double frameHeight = m_frameSizeY->value();
    const double area = frameWidth * frameHeight;
    if (frameWidth <= 0.0 || frameHeight <= 0.0 || area <= 0.0) {
        std::cerr << "Frame size must be positive for Demers area ratio export." << std::endl;
        return;
    }

    std::filesystem::create_directories("data");
    const QString defaultPath = QString::fromStdString((std::filesystem::path("data") / "demers_area_ratio_sweep.csv").string());
    const QString selectedPath = QFileDialog::getSaveFileName(
        const_cast<RectangularCartogramDemo*>(this),
        tr("Save Demers area ratio sweep"),
        defaultPath,
        tr("CSV files (*.csv);;All files (*)"));
    if (selectedPath.isEmpty()) return;

    std::ofstream out(selectedPath.toStdString());
    if (!out) {
        std::cerr << "Failed to open output file " << selectedPath.toStdString() << std::endl;
        return;
    }

    const auto samples = sweepSamples();

    const auto runConfigs = sweepRunConfigs();

    out << std::fixed << std::setprecision(8);
    out << "run,adaptive_layout,merge_heuristic,sample_index,container_aspect_ratio,log_container_aspect_ratio,container_width,container_height,squish_axis,squish_percent,signed_squish_percent,square_area_ratio\n";

    for (const auto &config : runConfigs) {
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const double width = samples[i].width;
            const double height = samples[i].height;
            const double aspectRatio = width / height;
            const double logAspectRatio = std::log(aspectRatio);

            auto runRel = makeSweepREL(
                m_relPtr,
                config.adaptiveLayout,
                config.heuristic,
                m_threshHoldRelaxation->value(),
                width,
                height);

            if (!runRel->isValidREL()) {
                out << config.runLabel << ','
                    << (config.adaptiveLayout ? "true" : "false") << ','
                    << (config.adaptiveLayout ? config.heuristicLabel : "n/a") << ','
                    << i << ','
                    << aspectRatio << ','
                    << logAspectRatio << ','
                    << width << ','
                    << height << ','
                    << samples[i].squishAxis << ','
                    << samples[i].squishPercent << ','
                    << samples[i].signedSquishPercent << ','
                    << "nan\n";
                continue;
            }

            DemersCartogram demers;
            demers.setFromREL(*runRel);
            double totalSquareArea = 0.0;
            for (const auto &position : demers.positions()) {
                totalSquareArea += CGAL::to_double(position.rectangle.area());
            }
            const double squareAreaRatio = demers.positions().empty()
                ? std::numeric_limits<double>::quiet_NaN()
                : totalSquareArea / (width * height);

            out << config.runLabel << ','
                << (config.adaptiveLayout ? "true" : "false") << ','
                << (config.adaptiveLayout ? config.heuristicLabel : "n/a") << ','
                << i << ','
                << aspectRatio << ','
                << logAspectRatio << ','
                << width << ','
                << height << ','
                << samples[i].squishAxis << ','
                << samples[i].squishPercent << ','
                << samples[i].signedSquishPercent << ','
                << squareAreaRatio << '\n';
        }
    }

    std::cout << "Demers area ratio sweep written to " << selectedPath.toStdString() << std::endl;
}

void RectangularCartogramDemo::exportCentroidVectorDistortionSweep() const {
    if (!m_relPtr) {
        std::cerr << "Load a REL before measuring local distortion metrics." << std::endl;
        return;
    }

    if (m_cartogramType == CHOROPLETH_MAP) {
        std::cerr << "Local distortion metrics are not implemented for choropleth maps." << std::endl;
        return;
    }

    if (m_regionCentroids.empty()) {
        std::cerr << "Load an IPE map before measuring local distortion metrics." << std::endl;
        return;
    }

    const double frameWidth = m_frameSizeX->value();
    const double frameHeight = m_frameSizeY->value();
    const std::size_t neighborCount = static_cast<std::size_t>(m_localMetricNeighborCount->value());
    if (frameWidth <= 0.0 || frameHeight <= 0.0) {
        std::cerr << "Frame size must be positive for local distortion export." << std::endl;
        return;
    }
    if (neighborCount == 0) {
        std::cerr << "Neighbor count must be positive for local distortion export." << std::endl;
        return;
    }

    std::filesystem::create_directories("data");
    const QString defaultPath = QString::fromStdString((std::filesystem::path("data") / "local_distortion_sweep.csv").string());
    const QString selectedPath = QFileDialog::getSaveFileName(
        const_cast<RectangularCartogramDemo*>(this),
        tr("Save local distortion sweep"),
        defaultPath,
        tr("CSV files (*.csv);;All files (*)"));
    if (selectedPath.isEmpty()) return;

    std::ofstream out(selectedPath.toStdString());
    if (!out) {
        std::cerr << "Failed to open output file " << selectedPath.toStdString() << std::endl;
        return;
    }

    const auto samples = sweepSamples();
    std::string cartogramTypeLabel;
    if (m_cartogramType == RECTANGULAR_CARTOGRAM) cartogramTypeLabel = "rectangular";
    else if (m_cartogramType == DEMERS_CARTOGRAM) cartogramTypeLabel = "demers";
    else if (m_cartogramType == DORLING_CARTOGRAM) cartogramTypeLabel = "dorling";
    else {
        std::cerr << "Unsupported cartogram type for local distortion export." << std::endl;
        return;
    }
    const auto runConfigs = sweepRunConfigs();

    out << std::fixed << std::setprecision(8);
    out << "run,cartogram_type,adaptive_layout,merge_heuristic,k,sample_index,container_aspect_ratio,log_container_aspect_ratio,container_width,container_height,squish_axis,squish_percent,signed_squish_percent,deform_k,ortho_order_k,distance_scale_factor,matched_region_count,neighbor_pair_count,ortho_violation_count,ortho_constraint_count\n";

    for (std::size_t i = 0; i < samples.size(); ++i) {
        const double width = samples[i].width;
        const double height = samples[i].height;
        const double aspectRatio = width / height;
        const double logAspectRatio = std::log(aspectRatio);

        std::cout << "Local distortion sweep sample " << i + 1 << "/" << samples.size()
                  << " at aspect ratio " << aspectRatio << std::endl;

        for (const auto &config : runConfigs) {
            auto runRel = makeSweepREL(
                m_relPtr,
                config.adaptiveLayout,
                config.heuristic,
                m_threshHoldRelaxation->value(),
                width,
                height);

            if (!runRel->isValidREL()) {
                out << config.runLabel << ','
                    << cartogramTypeLabel << ','
                    << (config.adaptiveLayout ? "true" : "false") << ','
                    << (config.adaptiveLayout ? config.heuristicLabel : "n/a") << ','
                    << neighborCount << ','
                    << i << ','
                    << aspectRatio << ','
                    << logAspectRatio << ','
                    << width << ','
                    << height << ','
                    << samples[i].squishAxis << ','
                    << samples[i].squishPercent << ','
                    << samples[i].signedSquishPercent << ','
                    << "nan,"
                    << "nan,"
                    << "nan,"
                    << 0 << ','
                    << 0 << ','
                    << 0 << ','
                    << 0 << '\n';
                continue;
            }

            RegionCentroidMap runCentroids;
            if (m_cartogramType == RECTANGULAR_CARTOGRAM) {
                auto runDual = std::make_shared<RectangularDual>(runRel);
                runDual->setFromREL();
                runCentroids = rectangularRegionCentroids(*runDual, *runRel);
            } else if (m_cartogramType == DEMERS_CARTOGRAM) {
                DemersCartogram runDemers;
                runDemers.setFromREL(*runRel);
                runCentroids = demersRegionCentroids(runDemers);
            } else {
                DorlingCartogram runDorling = makeSweepDorling(
                    m_relPtr,
                    config,
                    m_threshHoldRelaxation->value(),
                    width,
                    height,
                    m_regionCentroids,
                    m_regionMapBoundingBox,
                    m_dorlingForceIterSpinBox,
                    m_dorlingSeparationIterationsSpinBox,
                    m_dorlingAreaFractionSpinBox,
                    m_dorlingAdjacencyForceSpinBox,
                    m_dorlingMaxAdjacencyForceSpinBox,
                    m_dorlingRELDirectionalForceSpinBox,
                    m_dorlingOverlapForceSpinBox,
                    m_dorlingAnchorForceSpinBox,
                    m_dorlingAdjacencyPaddingSpinBox,
                    m_dorlingBoundaryPaddingSpinBox,
                    m_dorlingUseMapCentroidInitializationCheckBox,
                    m_dorlingAdaptiveInitializationModeComboBox);
                runCentroids = dorlingRegionCentroids(runDorling);
            }

            const auto metrics = localDistortionMetrics(
                m_regionCentroids,
                runCentroids,
                neighborCount);

            out << config.runLabel << ','
                << cartogramTypeLabel << ','
                << (config.adaptiveLayout ? "true" : "false") << ','
                << (config.adaptiveLayout ? config.heuristicLabel : "n/a") << ','
                << neighborCount << ','
                << i << ','
                << aspectRatio << ','
                << logAspectRatio << ','
                << width << ','
                << height << ','
                << samples[i].squishAxis << ','
                << samples[i].squishPercent << ','
                << samples[i].signedSquishPercent << ',';

            if (std::isnan(metrics.deformK)) out << "nan";
            else out << metrics.deformK;
            out << ',';

            if (std::isnan(metrics.orthoOrderK)) out << "nan";
            else out << metrics.orthoOrderK;
            out << ',';

            if (std::isnan(metrics.distanceScaleFactor)) out << "nan";
            else out << metrics.distanceScaleFactor;

            out << ',' << metrics.validSiteCount
                << ',' << metrics.validPairCount
                << ',' << metrics.orthogonalViolationCount
                << ',' << metrics.orthogonalConstraintCount
                << '\n';
        }
    }

    std::cout << "Local distortion sweep written to " << selectedPath.toStdString() << std::endl;
}

void RectangularCartogramDemo::exportDorlingStabilitySweep() const {
    if (!m_relPtr) {
        std::cerr << "Load a REL before generating Dorling stability statistics." << std::endl;
        return;
    }

    std::filesystem::create_directories("data");
    const QString defaultPath = QString::fromStdString((std::filesystem::path("data") / "dorling_stability.csv").string());
    const QString selectedPath = QFileDialog::getSaveFileName(
        const_cast<RectangularCartogramDemo*>(this),
        tr("Save Dorling stability sweep"),
        defaultPath,
        tr("CSV files (*.csv);;All files (*)"));
    if (selectedPath.isEmpty()) return;

    std::ofstream out(selectedPath.toStdString());
    if (!out) {
        std::cerr << "Failed to open output file " << selectedPath.toStdString() << std::endl;
        return;
    }

    const auto samples = sweepSamples();
    if (samples.size() < 2) {
        std::cerr << "Dorling stability sweep requires at least two samples." << std::endl;
        return;
    }

    const auto runConfigs = sweepRunConfigs();
    const double thresholdRelaxation = m_threshHoldRelaxation->value();

    out << std::fixed << std::setprecision(12);
    out << "variant,heuristic,step,from_width,from_height,to_width,to_height,aspect_ratio,to_squish_axis,to_squish_percent,to_signed_squish_percent,stability_rms,optimal_scale\n";

    for (const auto &config : runConfigs) {
        std::vector<DorlingCartogram> layouts;
        layouts.reserve(samples.size());

        for (const auto &sample : samples) {
            layouts.push_back(makeSweepDorling(
                m_relPtr,
                config,
                thresholdRelaxation,
                sample.width,
                sample.height,
                m_regionCentroids,
                m_regionMapBoundingBox,
                m_dorlingForceIterSpinBox,
                m_dorlingSeparationIterationsSpinBox,
                m_dorlingAreaFractionSpinBox,
                m_dorlingAdjacencyForceSpinBox,
                m_dorlingMaxAdjacencyForceSpinBox,
                m_dorlingRELDirectionalForceSpinBox,
                m_dorlingOverlapForceSpinBox,
                m_dorlingAnchorForceSpinBox,
                m_dorlingAdjacencyPaddingSpinBox,
                m_dorlingBoundaryPaddingSpinBox,
                m_dorlingUseMapCentroidInitializationCheckBox,
                m_dorlingAdaptiveInitializationModeComboBox));
        }

        for (std::size_t step = 0; step + 1 < samples.size(); ++step) {
            const BoundingBox fromBox{0.0, samples[step].width, -samples[step].height, 0.0};
            const BoundingBox toBox{0.0, samples[step + 1].width, -samples[step + 1].height, 0.0};
            const auto stability = dorlingStability(layouts[step], fromBox, layouts[step + 1], toBox);

            out << config.variantLabel << ','
                << config.heuristicLabel << ','
                << step << ','
                << samples[step].width << ','
                << samples[step].height << ','
                << samples[step + 1].width << ','
                << samples[step + 1].height << ','
                << (samples[step + 1].width / samples[step + 1].height) << ','
                << samples[step + 1].squishAxis << ','
                << samples[step + 1].squishPercent << ','
                << samples[step + 1].signedSquishPercent << ',';

            if (std::isnan(stability.rms)) out << "nan";
            else out << stability.rms;
            out << ',';
            if (std::isnan(stability.optimalScale)) out << "nan";
            else out << stability.optimalScale;
            out << '\n';
        }
    }

    std::cout << "Dorling stability sweep written to " << selectedPath.toStdString() << std::endl;
}

void RectangularCartogramDemo::exportDorlingOctantStabilitySweep() const {
    if (!m_relPtr) {
        std::cerr << "Load a REL before generating Dorling octant stability statistics." << std::endl;
        return;
    }

    std::filesystem::create_directories("data");
    const QString defaultPath = QString::fromStdString((std::filesystem::path("data") / "dorling_octant_stability.csv").string());
    const QString selectedPath = QFileDialog::getSaveFileName(
        const_cast<RectangularCartogramDemo*>(this),
        tr("Save Dorling octant stability sweep"),
        defaultPath,
        tr("CSV files (*.csv);;All files (*)"));
    if (selectedPath.isEmpty()) return;

    std::ofstream out(selectedPath.toStdString());
    if (!out) {
        std::cerr << "Failed to open output file " << selectedPath.toStdString() << std::endl;
        return;
    }

    const auto samples = sweepSamples();
    if (samples.size() < 2) {
        std::cerr << "Dorling octant stability sweep requires at least two samples." << std::endl;
        return;
    }

    const auto runConfigs = sweepRunConfigs();
    const double thresholdRelaxation = m_threshHoldRelaxation->value();

    out << std::fixed << std::setprecision(12);
    out << "variant,heuristic,step,from_width,from_height,to_width,to_height,aspect_ratio,to_squish_axis,to_squish_percent,to_signed_squish_percent,matched_region_count,compared_pair_count,changed_pair_count,total_circular_octant_shift,average_circular_octant_shift\n";

    for (const auto &config : runConfigs) {
        std::vector<RegionCentroidMap> centroidLayouts;
        centroidLayouts.reserve(samples.size());

        for (const auto &sample : samples) {
            const DorlingCartogram runDorling = makeSweepDorling(
                m_relPtr,
                config,
                thresholdRelaxation,
                sample.width,
                sample.height,
                m_regionCentroids,
                m_regionMapBoundingBox,
                m_dorlingForceIterSpinBox,
                m_dorlingSeparationIterationsSpinBox,
                m_dorlingAreaFractionSpinBox,
                m_dorlingAdjacencyForceSpinBox,
                m_dorlingMaxAdjacencyForceSpinBox,
                m_dorlingRELDirectionalForceSpinBox,
                m_dorlingOverlapForceSpinBox,
                m_dorlingAnchorForceSpinBox,
                m_dorlingAdjacencyPaddingSpinBox,
                m_dorlingBoundaryPaddingSpinBox,
                m_dorlingUseMapCentroidInitializationCheckBox,
                m_dorlingAdaptiveInitializationModeComboBox);
            centroidLayouts.push_back(dorlingRegionCentroids(runDorling));
        }

        for (std::size_t step = 0; step < samples.size(); ++step) {
            // Compare each destination with the preceding compression level.
            // The uncompressed 1:1 layout is its own baseline (zero change).
            const std::size_t to = step;
            const int signedSquish = samples[to].signedSquishPercent;
            const std::size_t from = signedSquish < 0 ? to + 1
                                  : signedSquish > 0 ? to - 1 : to;
            const auto metrics = octantDistortionMetrics(centroidLayouts[from], centroidLayouts[to]);

            out << config.variantLabel << ','
                << config.heuristicLabel << ','
                << step << ','
                << samples[from].width << ','
                << samples[from].height << ','
                << samples[to].width << ','
                << samples[to].height << ','
                << (samples[to].width / samples[to].height) << ','
                << samples[to].squishAxis << ','
                << samples[to].squishPercent << ','
                << samples[to].signedSquishPercent << ','
                << metrics.matchedRegionCount << ','
                << metrics.comparedPairCount << ','
                << metrics.changedPairCount << ','
                << metrics.totalCircularOctantShift << ',';

            if (std::isnan(metrics.averageCircularOctantShift)) out << "nan";
            else out << metrics.averageCircularOctantShift;
            out << '\n';
        }
    }

    std::cout << "Dorling octant stability sweep written to " << selectedPath.toStdString() << std::endl;
}

RegionCentroidMap RectangularCartogramDemo::currentVisualizationCentroids() const {
    if (m_rectangularDual && m_relPtr) {
        return rectangularRegionCentroids(*m_rectangularDual, *m_relPtr);
    }
    if (m_demers) {
        return demersRegionCentroids(*m_demers);
    }
    if (m_dorling) {
        return dorlingRegionCentroids(*m_dorling);
    }
    if (m_choroplethMap) {
        return choroplethRegionCentroids(*m_choroplethMap);
    }
    return {};
}

void RectangularCartogramDemo::rebuildVisualization() {
    m_cartogramType = static_cast<CartogramType>(m_cartogramTypeComboBox->currentData().toInt());

    m_relPtr->setUseCircularRegionSizes(m_cartogramType == DORLING_CARTOGRAM);

    m_renderer->clear();
    m_rectPainting.reset();
    m_demersPainting.reset();
    m_dorlingPainting.reset();
    m_choroplethPainting.reset();
    m_rectangularDual.reset();
    m_demers.reset();
    m_dorling.reset();
    m_choroplethMap.reset();
    m_relPainting.reset();

    if (m_cartogramType == RECTANGULAR_CARTOGRAM) {
        m_rectangularDual = std::make_shared<RectangularDual>(m_relPtr);
        m_rectangularDual->setFromREL();

        RectangularCartogramPainting::Options rectCartogramOptions;
        rectCartogramOptions.drawLabels = m_drawLabels->isChecked();
        m_rectPainting = std::make_shared<RectangularCartogramPainting>(m_rectangularDual, m_relPtr,
                                                                        rectCartogramOptions);
        m_renderer->addPainting(m_rectPainting, "RectangularCartogram");
    } else if (m_cartogramType == DEMERS_CARTOGRAM) {
        m_demers = std::make_shared<DemersCartogram>();
        m_demers->setFromREL(*m_relPtr);

        m_demersPainting = std::make_shared<DemersPainting>(m_demers, m_relPtr);
        m_demersPainting->drawLabels(m_drawLabels->isChecked());
        m_renderer->addPainting(m_demersPainting, "Demer's Cartogram");
    } else if (m_cartogramType == DORLING_CARTOGRAM) {
        m_dorling = std::make_shared<DorlingCartogram>();
        applyDorlingSettings(*m_dorling,
                             m_dorlingForceIterSpinBox,
                             m_dorlingSeparationIterationsSpinBox,
                             m_dorlingAreaFractionSpinBox,
                             m_dorlingAdjacencyForceSpinBox,
                             m_dorlingMaxAdjacencyForceSpinBox,
                             m_dorlingRELDirectionalForceSpinBox,
                             m_dorlingOverlapForceSpinBox,
                             m_dorlingAnchorForceSpinBox,
                             m_dorlingAdjacencyPaddingSpinBox,
                             m_dorlingBoundaryPaddingSpinBox,
                             m_dorlingUseMapCentroidInitializationCheckBox,
                             m_dorlingAdaptiveInitializationModeComboBox);
        m_dorling->setSourceMapCentroids(m_regionCentroids, m_regionMapBoundingBox);
        m_dorling->setFromREL(*m_relPtr);

        m_dorlingPainting = std::make_shared<DorlingPainting>(m_dorling, m_relPtr);
        m_dorlingPainting->drawLabels(m_drawLabels->isChecked());
        m_renderer->addPainting(m_dorlingPainting, "Dorling Cartogram");
    } else if (m_cartogramType == CHOROPLETH_MAP) {
        m_choroplethMap = std::make_shared<ChoroplethMap>(m_relPtr, m_regionMap);
        m_choroplethMap->forceIterationCount = choroForceIterSpinBox->value();
        m_choroplethMap->forceStepSize = forceStepSpinBox->value();
        m_choroplethMap->forceMaxMovement = forceMaxMovementSpinBox->value();
        m_choroplethMap->originalPosForce = originalPosForceSpinBox->value();
        m_choroplethMap->cartogramPosForce = cartogramPosForceSpinBox->value();
        m_choroplethMap->RELForce = RELForceSpinBox->value();
        m_choroplethMap->overlapForce = overlapForceSpinBox->value();
        m_choroplethMap->boundaryForce = boundaryForceSpinBox->value();
        m_choroplethMap->setUseValueColors(m_useValueColorRamp->isChecked());
        m_choroplethMap->setFromRel();

        m_choroplethPainting = std::make_shared<ChoroplethPainting>(m_choroplethMap, m_relPtr);
        m_renderer->addPainting(m_choroplethPainting, "Choropleth Painting");
    }

    m_relPainting = std::make_shared<RELPainting>(m_relPtr, m_rectangularDual, m_demers, m_dorling, m_choroplethMap);
    m_relPainting->drawRel(m_showREL->isChecked());
    m_renderer->addPainting(m_relPainting, "REL");
    m_renderer->update();
}

void RectangularCartogramDemo::rebuildRELFromCurrentInputs() {
    if (m_RELData.is_null()) return;

    const auto currentBoundingBox = m_relPtr ? m_relPtr->getBoundingBox() : std::optional<BoundingBox>{};

    processData();

    if (!m_regionMap.empty()) {
        m_relPtr->setValuesFromRegionMap(m_regionMap);
    }

    if (currentBoundingBox) {
        m_relPtr->setBoundingBox(*currentBoundingBox);
    }

    rebuildVisualization();
}


void RectangularCartogramDemo::loadRELData(const std::filesystem::path &dataPath) {
    std::cout << "loading data from " << dataPath << std::endl;

    auto ext = dataPath.extension();

    if (ext != ".json") {
        std::cerr << "Cannot load data from file type " << ext << std::endl;
        return;
    }
    std::ifstream f(dataPath);
    m_RELData = json::parse(f);
    processData();
    rebuildVisualization();
}

void RectangularCartogramDemo::loadWeightData(const std::filesystem::path &dataPath) {
    std::cout << "loading data from " << dataPath << std::endl;

    auto ext = dataPath.extension();

    if (ext != ".json") {
        std::cerr << "Cannot load data from file type " << ext << std::endl;
        return;
    }
    std::ifstream f(dataPath);
    m_weightData = json::parse(f);

    if (m_relPtr) {
        m_relPtr->setDataValuesFromJson(m_weightData);
        setCartogramFromREL();
    }
}

void RectangularCartogramDemo::loadMap(const std::filesystem::path &mapPath) {
    std::cout << "loading map from " << mapPath << std::endl;

    auto ext = mapPath.extension();
    if (ext != ".ipe") {
        std::cerr << "Cannot load map from file type " << ext << std::endl;
        return;
    }

    m_regionMap = ipeToRegionMap(mapPath);
    m_regionCentroids = regionCentroids(m_regionMap);
    m_regionMapBoundingBox = regionMapBoundingBox(m_regionMap);

    if (m_relPtr) {
        m_relPtr->setValuesFromRegionMap(m_regionMap);
        setCartogramFromREL();

        m_renderer->update();
    }
}

void RectangularCartogramDemo::processData() {
    std::cout << "processing data" << std::endl;

    try {
        m_rel.buildFromJson(m_RELData, m_useSquareAspectRatios->checkState()); // will validate & throw if errors found

        m_layoutGuide = std::make_shared<LayoutGuide>(m_RELData);

    } catch (const std::exception &e) {
        std::cerr << "Failed to load REL: " << e.what() << std::endl;
    }

    m_relPtr = std::make_shared<RegularEdgeLabeling>(m_rel);
    m_relPtr->setUseCircularRegionSizes(m_cartogramType == DORLING_CARTOGRAM);
    m_relPtr->enableAdaptiveLayout(m_useAdaptiveLayout->isChecked());
    m_relPtr->setThreshHoldRelaxation(m_threshHoldRelaxation->value());
    m_relPtr->setMergeHeuristic(static_cast<MergeHeuristic>(m_mergeHeuristicComboBox->currentIndex()));
    m_relPtr->setBoundingBox(BoundingBox{0, m_frameSizeX->value(), -m_frameSizeY->value(), 0});

    //90x100 for england base

    std::cout << "====== REL VALIDITY CHECK ======" << std::endl;
    m_relPtr->isValidREL(true);


    if (!m_weightData.is_null()) {
        m_relPtr->setDataValuesFromJson(m_weightData);

    }
}

void RectangularCartogramDemo::setCartogramFromREL() const {
    if (!m_relPtr || !m_relPtr->isValidREL()) return;

    if (m_rectangularDual) {
        m_rectangularDual->setFromREL();
    } else if (m_demers) {
        m_demers->setFromREL(*m_relPtr);
    } else if (m_dorling) {
        applyDorlingSettings(*m_dorling,
                             m_dorlingForceIterSpinBox,
                             m_dorlingSeparationIterationsSpinBox,
                             m_dorlingAreaFractionSpinBox,
                             m_dorlingAdjacencyForceSpinBox,
                             m_dorlingMaxAdjacencyForceSpinBox,
                             m_dorlingRELDirectionalForceSpinBox,
                             m_dorlingOverlapForceSpinBox,
                             m_dorlingAnchorForceSpinBox,
                             m_dorlingAdjacencyPaddingSpinBox,
                             m_dorlingBoundaryPaddingSpinBox,
                             m_dorlingUseMapCentroidInitializationCheckBox,
                             m_dorlingAdaptiveInitializationModeComboBox);
        m_dorling->setSourceMapCentroids(m_regionCentroids, m_regionMapBoundingBox);
        m_dorling->setFromREL(*m_relPtr);
    } else if (m_choroplethMap && !m_regionMap.empty()) {
        m_choroplethMap->setFromRel();
    }

    m_renderer->update();
}

void RectangularCartogramDemo::addGeneralTab() {
    auto *vWidget = new QWidget();
    m_tabs->addTab(vWidget, "General");
    auto *vLayout = new QVBoxLayout(vWidget);
    vLayout->setAlignment(Qt::AlignTop);
    //dockWidget->setWidget(vWidget);

    auto *inputSettings = new QLabel("<h3>Input</h3>", vWidget);
    auto loadRELButton = new QPushButton("Load REL (json)");
    auto loadWeightsButton = new QPushButton("Load weights (json)");
    auto loadMapButton = new QPushButton("Load map (ipe)");
    vLayout->addWidget(inputSettings);
    vLayout->addWidget(loadRELButton);
    vLayout->addWidget(loadWeightsButton);
    vLayout->addWidget(loadMapButton);

    auto *generalSettings = new QLabel("<h3>General Settings</h3>", vWidget);
    m_cartogramTypeComboBox = new QComboBox(vWidget);
    m_cartogramTypeComboBox->addItem("RectangularCartogram", CartogramType::RECTANGULAR_CARTOGRAM);
    m_cartogramTypeComboBox->addItem("DemersCartogram", CartogramType::DEMERS_CARTOGRAM);
    m_cartogramTypeComboBox->addItem("DorlingCartogram", CartogramType::DORLING_CARTOGRAM);
    m_cartogramTypeComboBox->addItem("ChoroplethMap", CartogramType::CHOROPLETH_MAP);
    m_cartogramTypeComboBox->setCurrentIndex(0);
    m_mergeHeuristicComboBox = new QComboBox(vWidget);
    m_mergeHeuristicComboBox->addItem("min-edge", MIN_EDGE);
    m_mergeHeuristicComboBox->addItem("min-weight", MIN_WEIGHT);
    m_mergeHeuristicComboBox->addItem("min-edge-min-weight", MIN_EDGE_MIN_WEIGHT);
    m_mergeHeuristicComboBox->addItem("min-max-path", MIN_MAX_PATH);
    m_mergeHeuristicComboBox->setCurrentIndex(3);

    m_useAdaptiveLayout = new QCheckBox("Use Adaptive Layout", vWidget);
    m_useAdaptiveLayout->setChecked(true);
    auto relaxationLabel = new QLabel("Critical Relaxation", vWidget);
    m_threshHoldRelaxation = new QDoubleSpinBox(vWidget);
    m_threshHoldRelaxation->setValue(0.3);
    m_threshHoldRelaxation->setMinimum(0);
    m_threshHoldRelaxation->setMaximum(1);
    m_threshHoldRelaxation->setSingleStep(0.1);
    auto frameSizeXLabel = new QLabel("Frame size X", vWidget);
    m_frameSizeX = new QDoubleSpinBox(vWidget);
    m_frameSizeX->setValue(666);
    m_frameSizeX->setMinimum(1);
    m_frameSizeX->setMaximum(5000);
    m_frameSizeX->setSingleStep(0.5);
    auto frameSizeYLabel = new QLabel("Frame size Y", vWidget);
    m_frameSizeY = new QDoubleSpinBox(vWidget);
    m_frameSizeY->setValue(666);
    m_frameSizeY->setMinimum(1);
    m_frameSizeY->setMaximum(5000);
    m_frameSizeY->setSingleStep(0.5);

    m_useSquareAspectRatios = new QCheckBox("Use Square Aspect Ratios", vWidget);
    m_useSquareAspectRatios->setChecked(true);
    vLayout->addWidget(generalSettings);
    vLayout->addWidget(m_useAdaptiveLayout);
    vLayout->addWidget(frameSizeXLabel);
    vLayout->addWidget(m_frameSizeX);
    vLayout->addWidget(frameSizeYLabel);
    vLayout->addWidget(m_frameSizeY);
    vLayout->addWidget(relaxationLabel);
    vLayout->addWidget(m_threshHoldRelaxation);
    vLayout->addWidget(m_cartogramTypeComboBox);
    vLayout->addWidget(m_mergeHeuristicComboBox);
    vLayout->addWidget(m_useSquareAspectRatios);


    auto *debugSettings = new QLabel("<h3>Debug settings</h3>", vWidget);
    m_showREL = new QCheckBox("Show REL");
    m_showREL->setChecked(false);
    m_drawLabels = new QCheckBox("Draw labels");
    m_drawLabels->setChecked(true);
    m_showLinearOrders = new QCheckBox("Show Linear Orders");
    m_showLinearOrders->setChecked(false);
    vLayout->addWidget(debugSettings);
    vLayout->addWidget(m_showREL);
    vLayout->addWidget(m_drawLabels);
    vLayout->addWidget(m_showLinearOrders);

    auto *btnExportIpeBatch = new QPushButton("Export Cartogram Ipe Batch");
    vLayout->addWidget(btnExportIpeBatch);
    connect(btnExportIpeBatch, &QPushButton::clicked, this, &RectangularCartogramDemo::exportCartogramIpeBatch);

    auto *statsLabel = new QLabel("<h3>Stats</h3>", vWidget);
    auto *btnAspectRatioDeviation = new QPushButton("Aspect Ratio Deviation");
    auto *btnOctantDistortion = new QPushButton("Octant Distortion");
    auto *btnExportAspectRatioDeviationSweep = new QPushButton("Export Aspect Ratio Sweep");
    auto *btnExportDemersAreaRatioSweep = new QPushButton("Export Demers Area Ratio Sweep");
    auto *localMetricNeighborCountLabel = new QLabel("Local metric k", vWidget);
    m_localMetricNeighborCount = new QSpinBox(vWidget);
    m_localMetricNeighborCount->setMinimum(1);
    m_localMetricNeighborCount->setMaximum(1000);
    m_localMetricNeighborCount->setValue(8);
    auto *btnMeasureCentroidVectorDistortion = new QPushButton("Measure local distortion metrics");
    auto *btnGenerateDorlingStabilityStats = new QPushButton("Generate Dorling Stability Stats");
    auto *btnGenerateDorlingOctantStabilityStats = new QPushButton("Generate Dorling Octant Stability Stats");
    vLayout->addWidget(statsLabel);
    vLayout->addWidget(btnAspectRatioDeviation);
    vLayout->addWidget(btnOctantDistortion);
    vLayout->addWidget(btnExportAspectRatioDeviationSweep);
    vLayout->addWidget(btnExportDemersAreaRatioSweep);
    vLayout->addWidget(localMetricNeighborCountLabel);
    vLayout->addWidget(m_localMetricNeighborCount);
    vLayout->addWidget(btnMeasureCentroidVectorDistortion);
    vLayout->addWidget(btnGenerateDorlingStabilityStats);
    vLayout->addWidget(btnGenerateDorlingOctantStabilityStats);

    // EDGE SELECTION/MANIPULATION BUTTONS
    auto *selectionLabel = new QLabel("<h3>Selection Actions</h3>", vWidget);
    auto *btnFlipColor = new QPushButton("Flip Color");
    auto *btnFlipDiagCW = new QPushButton("Flip Diagonal ▶ (CW)");
    auto *btnFlipDiagCCW = new QPushButton("Flip Diagonal ◀ (CCW)");
    auto *btnMergeLeftmostEdge = new QPushButton("Merge Leftmost Edge");
    auto *btnMergeRightMostEdge = new QPushButton("Merge Rightmost Edge");
    auto *btnMergeSegmentFromLeft = new QPushButton("Merge Segment (from left)");
    auto *btnMergeSegmentFromRight = new QPushButton("Merge Segment (from right)");
    auto *btnClearSelection = new QPushButton("Clear Selection");
    auto *btnValidateFlipColor = new QPushButton("Validate Flip Color");

    vLayout->addWidget(selectionLabel);
    vLayout->addWidget(btnValidateFlipColor);
    vLayout->addWidget(btnFlipColor);
    vLayout->addWidget(btnFlipDiagCW);
    vLayout->addWidget(btnFlipDiagCCW);
    vLayout->addWidget(btnMergeLeftmostEdge);
    vLayout->addWidget(btnMergeRightMostEdge);
    vLayout->addWidget(btnMergeSegmentFromLeft);
    vLayout->addWidget(btnMergeSegmentFromRight);
    vLayout->addWidget(btnClearSelection);

    connect(loadRELButton, &QPushButton::clicked, [this, loadRELButton]() {
        QString startDir = QString::fromStdString(m_settings.getString("dir", "data"));
        std::filesystem::path filePath = QFileDialog::getOpenFileName(this, tr("Select region data file"), startDir).
                toStdString();
        if (filePath.empty()) return;

        m_settings.setString("dir", filePath.parent_path().string());

        loadRELData(filePath);
        loadRELButton->setText(QString::fromStdString(filePath.filename().string()));
    });

    connect(loadWeightsButton, &QPushButton::clicked, [this, loadWeightsButton]() {
        QString startDir = QString::fromStdString(m_settings.getString("dir", "data"));
        std::filesystem::path filePath = QFileDialog::getOpenFileName(this, tr("Select region data file"), startDir).
                toStdString();
        if (filePath.empty()) return;

        loadWeightData(filePath);
        loadWeightsButton->setText(QString::fromStdString(filePath.filename().string()));
    });

    connect(loadMapButton, &QPushButton::clicked, [this, loadMapButton]() {
        QString startDir = QString::fromStdString(m_settings.getString("dir", "data"));
        std::filesystem::path filePath = QFileDialog::getOpenFileName(this, tr("Select map file"), startDir).
                toStdString();
        if (filePath.empty()) return;

        loadMap(filePath);
        loadMapButton->setText(QString::fromStdString(filePath.filename().string()));
    });

    connect(m_useAdaptiveLayout, &QCheckBox::toggled, [this]() {
        if (!m_relPtr) return;

        m_relPtr->enableAdaptiveLayout(m_useAdaptiveLayout->isChecked());
        m_relPtr->adjustToBB();
        setCartogramFromREL();
    });

    connect(m_threshHoldRelaxation, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr) return;

        m_relPtr->setThreshHoldRelaxation(m_threshHoldRelaxation->value());
        m_relPtr->adjustToBB();
        setCartogramFromREL();
    });

    connect(m_frameSizeX, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr) return;

        m_relPtr->setBoundingBox(BoundingBox{0, m_frameSizeX->value(), 0, m_frameSizeY->value()});
        setCartogramFromREL();
    });
    connect(m_frameSizeY, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr) return;

        m_relPtr->setBoundingBox(BoundingBox{0, m_frameSizeX->value(), 0, m_frameSizeY->value()});
        setCartogramFromREL();
    });

    connect(m_useSquareAspectRatios, &QCheckBox::toggled, [this](bool checked) {
        if (!m_relPtr) return;

        m_relPtr->setUseSquareAspectRatios(checked);
        rebuildRELFromCurrentInputs();
    });

    connect(m_showREL, &QCheckBox::toggled, [this]() {
        if (!m_relPainting) return;

        m_relPainting->drawRel(m_showREL->isChecked());
        m_renderer->update();
    });

    connect(m_drawLabels, &QCheckBox::toggled, [this]() {
        if (m_rectPainting)
            m_rectPainting->drawLabels(m_drawLabels->isChecked());

        if (m_demers)
            m_demersPainting->drawLabels(m_drawLabels->isChecked());
        if (m_dorling)
            m_dorlingPainting->drawLabels(m_drawLabels->isChecked());

        m_renderer->update();
    });

    connect(m_showLinearOrders, &QCheckBox::toggled, [this]() {
        if (!m_rectPainting) return;

        m_rectPainting->drawLinearOrders(m_showLinearOrders->isChecked());
        m_renderer->update();
    });

    connect(m_cartogramTypeComboBox, qOverload<int>(&QComboBox::currentIndexChanged), [this](int index) {
        m_cartogramType = static_cast<CartogramType>(m_cartogramTypeComboBox->itemData(index).toInt());

        if (!m_relPtr) return;
        rebuildVisualization();
    });

    connect(m_mergeHeuristicComboBox, qOverload<int>(&QComboBox::currentIndexChanged), [this](int index) {
        if (!m_relPtr) return;

        m_relPtr->setMergeHeuristic(static_cast<MergeHeuristic>(m_mergeHeuristicComboBox->itemData(index).toInt()));
        m_relPtr->adjustToBB();

        setCartogramFromREL();
    });

    connect(btnAspectRatioDeviation, &QPushButton::clicked, [this]() {
        if (!m_rectPainting) return;

        std::cout << "Total aspect ratio deviation = " << m_rectangularDual->averageAspectRatioDeviation() << std::endl;
    });

    connect(btnOctantDistortion, &QPushButton::clicked, [this]() {
        if (m_regionCentroids.empty()) {
            std::cerr << "Load an IPE map before measuring octant distortion." << std::endl;
            return;
        }

        const auto currentCentroids = currentVisualizationCentroids();
        if (currentCentroids.empty()) {
            std::cerr << "No active cartogram centroids available for octant distortion." << std::endl;
            return;
        }

        const auto metrics = octantDistortionMetrics(m_regionCentroids, currentCentroids);
        std::cout << "Octant distortion total = " << metrics.totalCircularOctantShift
                  << " across " << metrics.comparedPairCount
                  << " ordered pairs; changed pairs = " << metrics.changedPairCount
                  << "; average shift = " << metrics.averageCircularOctantShift
                  << std::endl;
    });

    connect(btnExportAspectRatioDeviationSweep, &QPushButton::clicked, [this]() {
        exportAspectRatioDeviationSweep();
    });

    connect(btnExportDemersAreaRatioSweep, &QPushButton::clicked, [this]() {
        exportDemersAreaRatioSweep();
    });

    connect(btnMeasureCentroidVectorDistortion, &QPushButton::clicked, [this]() {
        exportCentroidVectorDistortionSweep();
    });

    connect(btnGenerateDorlingStabilityStats, &QPushButton::clicked, [this]() {
        exportDorlingStabilitySweep();
    });

    connect(btnGenerateDorlingOctantStabilityStats, &QPushButton::clicked, [this]() {
        exportDorlingOctantStabilitySweep();
    });

    connect(btnClearSelection, &QPushButton::clicked, [this]() {
        if (m_relPainting) {
            m_relPainting->clearSelection();
            m_renderer->update();
        }
    });

    connect(btnFlipColor, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        for (int he: sels) {
            bool ok = m_relPtr->flipEdgeColor(he);
            m_relPtr->fixEdgeDirection(he);
            if (!ok) std::cerr << "flipEdgeColor failed for halfedge " << he << "\n";
        }
        // after mutating REL, rebuild dual & segment geometry:
        setCartogramFromREL();
    });

    connect(btnValidateFlipColor, &QPushButton::clicked, [this]() {
       if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        for (int he: sels) {
            bool ok = m_relPtr->hasValidEdgeColorFlip(he);
            if (ok) std::cout << "Half edge " << he << " can be flipped." << std::endl;
            else std::cout << "Half edge " << he << " cannot be flipped." << std::endl;
        }
    });

    connect(btnFlipDiagCW, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        for (int he: sels) {
            int heCan = m_relPtr->canonicalHalfEdge(he);
            bool ok = m_relPtr->flipEdgeDiagonally(heCan, /*clockwise=*/true);

            //bool ok = m_relPtr->flipEdgeDiagonally(heCan, /*clockwise=*/true);
            if (!ok) std::cerr << "flipEdgeDiagonally(cw) failed for halfedge " << he << "\n";
        }
        setCartogramFromREL();
    });

    connect(btnFlipDiagCCW, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        for (int he: sels) {
            int heCan = m_relPtr->canonicalHalfEdge(he);
            bool ok = m_relPtr->flipEdgeDiagonally(heCan, /*clockwise=*/false);
            //bool ok = m_relPtr->flipEdgeDiagonally(heCan, /*clockwise=*/false);
            if (!ok) std::cerr << "flipEdgeDiagonally(ccw) failed for halfedge " << he << "\n";
        }
        setCartogramFromREL();
    });

    connect(btnMergeLeftmostEdge, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        if (sels.size() > 1) {
            std::cerr << "Can only merge one edge at the time. " << std::endl;
            return;
        }
        for (int he: sels) {
            if (m_relPtr->getHalfEdges()[he].color == RED) {
                m_relPtr->mergeLeftMostRedEdge(he);
            } else if (m_relPtr->getHalfEdges()[he].color == BLUE) {
                m_relPtr->mergeLowestBlueEdge(he);
            }
            m_relPainting->clearSelection();
        }

        setCartogramFromREL();
    });

    connect(btnMergeRightMostEdge, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        if (sels.size() > 1) {
            std::cerr << "Can only merge one edge at the time. " << std::endl;
            return;
        }
        for (int he: sels) {
            if (m_relPtr->getHalfEdges()[he].color == RED) {
                m_relPtr->mergeRightMostRedEdge(he);
            } else if (m_relPtr->getHalfEdges()[he].color == BLUE) {
                m_relPtr->mergeHighestBlueEdge(he);
            }
            m_relPainting->clearSelection();
        }

        setCartogramFromREL();
    });

    connect(btnMergeSegmentFromLeft, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        if (sels.size() > 1) {
            std::cerr << "Can only merge one edge at the time. " << std::endl;
            return;
        }
        for (int he: sels) {
            if (m_relPtr->getHalfEdges()[he].color == RED) {
                m_relPtr->mergeMaxHorizontalSegmentFromLeft(he);
            } else if (m_relPtr->getHalfEdges()[he].color == BLUE) {
                m_relPtr->mergeMaxVerticalSegmentFromBottom(he);
            }
            m_relPainting->clearSelection();
        }

        setCartogramFromREL();
    });

    connect(btnMergeSegmentFromRight, &QPushButton::clicked, [this]() {
        if (!m_relPtr || !m_relPainting) return;
        const auto sels = m_relPainting->getSelectedHalfEdges();
        if (sels.empty()) return;
        if (sels.size() > 1) {
            std::cerr << "Can only merge one edge at the time. " << std::endl;
            return;
        }
        for (int he: sels) {
            if (m_relPtr->getHalfEdges()[he].color == RED) {
                m_relPtr->mergeMaxHorizontalSegmentFromRight(he);
            } else if (m_relPtr->getHalfEdges()[he].color == BLUE) {
                m_relPtr->mergeMaxVerticalSegmentFromTop(he);
            }
            m_relPainting->clearSelection();
        }

        setCartogramFromREL();
    });

    connect(m_renderer, &GeometryWidget::clicked, [this](Point<Inexact> pt) {
        if (!m_relPainting) return;
        float wx = static_cast<float>(pt.x());
        float wy = static_cast<float>(pt.y());
        int he = m_relPainting->pickAndToggleHalfEdgeNear(wx, wy, 8.0 /*tolerance*/);
        if (he >= 0) {
            he = m_rel.getCanonicalHalfEdge(he);
            // optional: print / debug
            std::cout << "Toggled selection halfedge " << he << " " << m_rel.getHalfEdges()[he].twin << "\n";
            int leftQuad = m_rel.getFlippableEdgeInLeftQuad(he);
            int rightQuad = m_rel.getFlippableEdgeInRightQuad(he);
            std::cout << "leftquad he: " << leftQuad << " " << m_rel.getHalfEdges()[leftQuad].twin << std::endl;
            std::cout << "rightquad he: " << rightQuad << " " << m_rel.getHalfEdges()[rightQuad].twin << std::endl;
            m_renderer->update();
        }
    });

    // Start bounding box dragging
    connect(m_renderer, &GeometryWidget::dragStarted, this, [this](Point<Inexact> pt) {
        if (!m_relPtr) return;

        auto optbb = m_relPtr->getBoundingBox();
        if (!optbb) return;
        const auto &bb = *optbb;

        double hx = bb.right;
        double hy = bb.top;

        double wx = static_cast<double>(pt.x());
        double wy = static_cast<double>(pt.y());
        double dx = wx - hx;
        double dy = wy - hy;
        double d2 = dx * dx + dy * dy;

        // std::cout << "checking distance for click" << std::endl;
        //
        // std::cout << std::fixed << std::setprecision(6);
        // std::cout << "checking distance for click\n";
        // std::cout << " bb.right,bb.top = (" << hx << ", " << hy << ")\n";
        // std::cout << " pt.x(),pt.y()   = (" << wx << ", " << wy << ")\n";
        // std::cout << " dx,dy = (" << dx << "," << dy << ") d2=" << d2 << "\n";
        // std::cout << " handle tolerance (squared) = " << (m_bboxHandleTolerance*m_bboxHandleTolerance) << "\n";
        if (d2 <= m_bboxHandleTolerance * m_bboxHandleTolerance) {
            m_bboxDragging = true;
            m_dragStartWorld = Point<Inexact>(wx, wy);
            m_bboxBeforeDrag = bb;
        }
    });

    // Update bounding box while dragging
    connect(m_renderer, &GeometryWidget::dragMoved, this, [this](Point<Inexact> pt) {
        if (!m_bboxDragging) return;
        if (!m_relPtr) return;

        //std::cout << "updating bb" << std::endl;

        double newRight = static_cast<double>(pt.x());
        double newTop = static_cast<double>(pt.y());
        double left = m_bboxBeforeDrag.left;
        double bottom = m_bboxBeforeDrag.bottom;

        //clamp to min size
        if (newRight < left + m_bboxMinWidth) newRight = left + m_bboxMinWidth;
        if (newTop < bottom + m_bboxMinHeight) newTop = bottom + m_bboxMinHeight;

        BoundingBox newbb;
        newbb.left = left;
        newbb.right = newRight;
        newbb.bottom = bottom;
        newbb.top = newTop;

        m_relPtr->setBoundingBox(newbb);

        setCartogramFromREL();
    });

    connect(m_renderer, &GeometryWidget::dragEnded, this, [this](const Point<Inexact> &pt) {
        if (!m_bboxDragging) return;
        m_bboxDragging = false;
    });
}

void RectangularCartogramDemo::addDorlingTab() {
    auto* dorlingSettings = new QWidget();
    m_tabs->addTab(dorlingSettings, "Dorling");
    auto* vLayout = new QVBoxLayout(dorlingSettings);
    vLayout->setAlignment(Qt::AlignTop);

    auto iterationsLabel = new QLabel("Force iterations");
    vLayout->addWidget(iterationsLabel);
    m_dorlingForceIterSpinBox = new QSpinBox();
    m_dorlingForceIterSpinBox->setSuffix(" iters");
    m_dorlingForceIterSpinBox->setMinimum(0);
    m_dorlingForceIterSpinBox->setMaximum(10000.0);
    m_dorlingForceIterSpinBox->setValue(1000);
    vLayout->addWidget(m_dorlingForceIterSpinBox);

    auto separationIterationsLabel = new QLabel("Separation iters per attraction");
    vLayout->addWidget(separationIterationsLabel);
    m_dorlingSeparationIterationsSpinBox = new QSpinBox();
    m_dorlingSeparationIterationsSpinBox->setSuffix(" sep");
    m_dorlingSeparationIterationsSpinBox->setMinimum(1);
    m_dorlingSeparationIterationsSpinBox->setMaximum(100);
    m_dorlingSeparationIterationsSpinBox->setValue(4);
    vLayout->addWidget(m_dorlingSeparationIterationsSpinBox);

    auto areaFractionLabel = new QLabel("Area fraction");
    vLayout->addWidget(areaFractionLabel);
    m_dorlingAreaFractionSpinBox = new QDoubleSpinBox();
    m_dorlingAreaFractionSpinBox->setMinimum(0.0);
    m_dorlingAreaFractionSpinBox->setMaximum(1.0);
    m_dorlingAreaFractionSpinBox->setDecimals(5);
    m_dorlingAreaFractionSpinBox->setSingleStep(0.05);
    m_dorlingAreaFractionSpinBox->setValue(0.5);
    vLayout->addWidget(m_dorlingAreaFractionSpinBox);

    auto adjacencyForceLabel = new QLabel("Adjacency force");
    vLayout->addWidget(adjacencyForceLabel);
    m_dorlingAdjacencyForceSpinBox = new QDoubleSpinBox();
    m_dorlingAdjacencyForceSpinBox->setMinimum(0.0);
    m_dorlingAdjacencyForceSpinBox->setDecimals(4);
    m_dorlingAdjacencyForceSpinBox->setSingleStep(0.01);
    m_dorlingAdjacencyForceSpinBox->setValue(0.01);
    vLayout->addWidget(m_dorlingAdjacencyForceSpinBox);

    auto maxAdjacencyForceLabel = new QLabel("Max adjacency force");
    vLayout->addWidget(maxAdjacencyForceLabel);
    m_dorlingMaxAdjacencyForceSpinBox = new QDoubleSpinBox();
    m_dorlingMaxAdjacencyForceSpinBox->setMinimum(0.0);
    m_dorlingMaxAdjacencyForceSpinBox->setMaximum(1000.0);
    m_dorlingMaxAdjacencyForceSpinBox->setDecimals(4);
    m_dorlingMaxAdjacencyForceSpinBox->setSingleStep(0.1);
    m_dorlingMaxAdjacencyForceSpinBox->setValue(2.5);
    vLayout->addWidget(m_dorlingMaxAdjacencyForceSpinBox);

    auto relDirectionalForceLabel = new QLabel("REL direction force");
    vLayout->addWidget(relDirectionalForceLabel);
    m_dorlingRELDirectionalForceSpinBox = new QDoubleSpinBox();
    m_dorlingRELDirectionalForceSpinBox->setMinimum(0.0);
    m_dorlingRELDirectionalForceSpinBox->setMaximum(100.0);
    m_dorlingRELDirectionalForceSpinBox->setDecimals(4);
    m_dorlingRELDirectionalForceSpinBox->setSingleStep(0.02);
    m_dorlingRELDirectionalForceSpinBox->setValue(0);
    vLayout->addWidget(m_dorlingRELDirectionalForceSpinBox);

    auto overlapForceLabel = new QLabel("Overlap force");
    vLayout->addWidget(overlapForceLabel);
    m_dorlingOverlapForceSpinBox = new QDoubleSpinBox();
    m_dorlingOverlapForceSpinBox->setMinimum(0.0);
    m_dorlingOverlapForceSpinBox->setMaximum(10.0);
    m_dorlingOverlapForceSpinBox->setDecimals(4);
    m_dorlingOverlapForceSpinBox->setSingleStep(0.4);
    m_dorlingOverlapForceSpinBox->setValue(1);
    vLayout->addWidget(m_dorlingOverlapForceSpinBox);

    auto anchorForceLabel = new QLabel("Anchor force");
    vLayout->addWidget(anchorForceLabel);
    m_dorlingAnchorForceSpinBox = new QDoubleSpinBox();
    m_dorlingAnchorForceSpinBox->setMinimum(0.0);
    m_dorlingAnchorForceSpinBox->setMaximum(10.0);
    m_dorlingAnchorForceSpinBox->setDecimals(4);
    m_dorlingAnchorForceSpinBox->setSingleStep(0.005);
    m_dorlingAnchorForceSpinBox->setValue(0);
    vLayout->addWidget(m_dorlingAnchorForceSpinBox);

    auto adjacencyPaddingLabel = new QLabel("Adjacency padding");
    vLayout->addWidget(adjacencyPaddingLabel);
    m_dorlingAdjacencyPaddingSpinBox = new QDoubleSpinBox();
    m_dorlingAdjacencyPaddingSpinBox->setMinimum(0.0);
    m_dorlingAdjacencyPaddingSpinBox->setMaximum(100.0);
    m_dorlingAdjacencyPaddingSpinBox->setDecimals(3);
    m_dorlingAdjacencyPaddingSpinBox->setSingleStep(0.5);
    m_dorlingAdjacencyPaddingSpinBox->setValue(0.01);
    vLayout->addWidget(m_dorlingAdjacencyPaddingSpinBox);

    auto boundaryPaddingLabel = new QLabel("Boundary padding");
    vLayout->addWidget(boundaryPaddingLabel);
    m_dorlingBoundaryPaddingSpinBox = new QDoubleSpinBox();
    m_dorlingBoundaryPaddingSpinBox->setMinimum(0.0);
    m_dorlingBoundaryPaddingSpinBox->setMaximum(10.0);
    m_dorlingBoundaryPaddingSpinBox->setDecimals(6);
    m_dorlingBoundaryPaddingSpinBox->setSingleStep(0.0001);
    m_dorlingBoundaryPaddingSpinBox->setValue(0.000001);
    vLayout->addWidget(m_dorlingBoundaryPaddingSpinBox);

    auto adaptiveInitializationLabel = new QLabel("Adaptive init");
    vLayout->addWidget(adaptiveInitializationLabel);
    m_dorlingAdaptiveInitializationModeComboBox = new QComboBox();
    m_dorlingAdaptiveInitializationModeComboBox->addItem(
        "Layout guide order + weights",
        static_cast<int>(AdaptiveDorlingInitializationMode::LayoutGuideOrderWeighted));
    m_dorlingAdaptiveInitializationModeComboBox->addItem(
        "Layout guide order",
        static_cast<int>(AdaptiveDorlingInitializationMode::LayoutGuideOrder));
    m_dorlingAdaptiveInitializationModeComboBox->addItem(
        "Rectangular cart centers",
        static_cast<int>(AdaptiveDorlingInitializationMode::RectangularCartogramCenters));

    vLayout->addWidget(m_dorlingAdaptiveInitializationModeComboBox);

    m_dorlingUseMapCentroidInitializationCheckBox =
        new QCheckBox("map centroids - non-adaptive");
    m_dorlingUseMapCentroidInitializationCheckBox->setChecked(true);
    vLayout->addWidget(m_dorlingUseMapCentroidInitializationCheckBox);

    auto updateDorling = [this]() {
        if (!m_relPtr || !m_dorling) return;
        applyDorlingSettings(*m_dorling,
                             m_dorlingForceIterSpinBox,
                             m_dorlingSeparationIterationsSpinBox,
                             m_dorlingAreaFractionSpinBox,
                             m_dorlingAdjacencyForceSpinBox,
                             m_dorlingMaxAdjacencyForceSpinBox,
                             m_dorlingRELDirectionalForceSpinBox,
                             m_dorlingOverlapForceSpinBox,
                             m_dorlingAnchorForceSpinBox,
                             m_dorlingAdjacencyPaddingSpinBox,
                             m_dorlingBoundaryPaddingSpinBox,
                             m_dorlingUseMapCentroidInitializationCheckBox,
                             m_dorlingAdaptiveInitializationModeComboBox);
        setCartogramFromREL();
    };

    connect(m_dorlingForceIterSpinBox, qOverload<int>(&QSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingSeparationIterationsSpinBox, qOverload<int>(&QSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingAreaFractionSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingAdjacencyForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingMaxAdjacencyForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingRELDirectionalForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingOverlapForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingAnchorForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingAdjacencyPaddingSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingBoundaryPaddingSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingAdaptiveInitializationModeComboBox, qOverload<int>(&QComboBox::currentIndexChanged), [updateDorling]() { updateDorling(); });
    connect(m_dorlingUseMapCentroidInitializationCheckBox, &QCheckBox::toggled, [updateDorling]() { updateDorling(); });
}

void RectangularCartogramDemo::addChoroplethTab() {
    auto* choroplethSettings = new QWidget();
    m_tabs->addTab(choroplethSettings, "Choropleth");
    auto* vLayout = new QVBoxLayout(choroplethSettings);
    vLayout->setAlignment(Qt::AlignTop);

    auto forceIterLabel = new QLabel("Force iterations");
    vLayout->addWidget(forceIterLabel);
    choroForceIterSpinBox = new QSpinBox();
    choroForceIterSpinBox->setSuffix(" iters");
    choroForceIterSpinBox->setValue(10);
    choroForceIterSpinBox->setSingleStep(1);
    vLayout->addWidget(choroForceIterSpinBox);

    auto forceStepLabel = new QLabel("Force step size");
    vLayout->addWidget(forceStepLabel);
    forceStepSpinBox = new QDoubleSpinBox();
    forceStepSpinBox->setValue(0.05);
    forceStepSpinBox->setSingleStep(0.05);
    vLayout->addWidget(forceStepSpinBox);

    auto forceMaxMovementLabel = new QLabel("Max Force movement");
    vLayout->addWidget(forceMaxMovementLabel);
    forceMaxMovementSpinBox = new QDoubleSpinBox();
    forceMaxMovementSpinBox->setValue(1);
    forceMaxMovementSpinBox->setSingleStep(0.5);
    vLayout->addWidget(forceMaxMovementSpinBox);

    auto originalPosForceLabel = new QLabel("og pos force");
    vLayout->addWidget(originalPosForceLabel);
    originalPosForceSpinBox = new QDoubleSpinBox();
    //originalForceSpinBox->setSuffix(" :og pos force");
    originalPosForceSpinBox->setValue(0);
    originalPosForceSpinBox->setMinimum(0);
    //originalPosForceSpinBox->setMaximum(5);
    originalPosForceSpinBox->setSingleStep(0.005);
    vLayout->addWidget(originalPosForceSpinBox);

    auto cartoForcelabel = new QLabel("Cartogram force");
    vLayout->addWidget(cartoForcelabel);
    cartogramPosForceSpinBox = new QDoubleSpinBox();
    cartogramPosForceSpinBox->setValue(0);
    cartogramPosForceSpinBox->setMinimum(0);
    //cartogramPosForceSpinBox->setMaximum(5);
    cartogramPosForceSpinBox->setSingleStep(0.005);
    vLayout->addWidget(cartogramPosForceSpinBox);

    auto RELForceLabel = new QLabel("REL force");
    vLayout->addWidget(RELForceLabel);
    RELForceSpinBox = new QDoubleSpinBox();
    RELForceSpinBox->setValue(0);
    RELForceSpinBox->setMinimum(0);
    //RELForceSpinBox->setMaximum(5);
    RELForceSpinBox->setSingleStep(1);
    vLayout->addWidget(RELForceSpinBox);

    auto overlapForceLabel = new QLabel("overlap force");
    vLayout->addWidget(overlapForceLabel);
    overlapForceSpinBox = new QDoubleSpinBox();
    overlapForceSpinBox->setValue(10);
    overlapForceSpinBox->setMinimum(0);
    //overlapForceSpinBox->setMaximum(5);
    overlapForceSpinBox->setSingleStep(1);
    vLayout->addWidget(overlapForceSpinBox);

    auto boundaryForceLabel = new QLabel("boundary force");
    vLayout->addWidget(boundaryForceLabel);
    boundaryForceSpinBox = new QDoubleSpinBox();
    boundaryForceSpinBox->setValue(99);
    boundaryForceSpinBox->setMinimum(0);
    //boundaryForceSpinBox->setMaximum(5);
    boundaryForceSpinBox->setSingleStep(1);
    vLayout->addWidget(boundaryForceSpinBox);

    m_useValueColorRamp = new QCheckBox("Color by value", choroplethSettings);
    m_useValueColorRamp->setChecked(true);
    vLayout->addWidget(m_useValueColorRamp);

    connect(choroForceIterSpinBox, qOverload<int>(&QSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->forceIterationCount = choroForceIterSpinBox->value();
        setCartogramFromREL();
    });
    connect(forceStepSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->forceStepSize = forceStepSpinBox->value();
        setCartogramFromREL();
    });
    connect(forceMaxMovementSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->forceMaxMovement = forceMaxMovementSpinBox->value();
        setCartogramFromREL();
    });
    connect(originalPosForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->originalPosForce = originalPosForceSpinBox->value();
        setCartogramFromREL();
    });
    connect(cartogramPosForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->cartogramPosForce = cartogramPosForceSpinBox->value();
        setCartogramFromREL();
    });
    connect(RELForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->RELForce = RELForceSpinBox->value();
        setCartogramFromREL();
    });
    connect(overlapForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->overlapForce = overlapForceSpinBox->value();
        setCartogramFromREL();
    });
    connect(boundaryForceSpinBox, qOverload<double>(&QDoubleSpinBox::valueChanged), [this]() {
        if (!m_relPtr || !m_choroplethMap) return;
        m_choroplethMap->boundaryForce = boundaryForceSpinBox->value();
        setCartogramFromREL();
    });
    connect(m_useValueColorRamp, &QCheckBox::toggled, [this](bool checked) {
        if (!m_choroplethMap) return;
        m_choroplethMap->setUseValueColors(checked);
        m_renderer->update();
    });

}

void RectangularCartogramDemo::addVideoTab() {
    auto* videoSettings = new QWidget();
    m_tabs->addTab(videoSettings, "Video");
    auto* vLayout = new QVBoxLayout(videoSettings);
    vLayout->setAlignment(Qt::AlignTop);

    auto *videoLabel = new QLabel("<h3>Stats</h3>");
    auto *btnStartVid = new QPushButton("Start Video");
    auto *cycleLabel = new QLabel("Cycle duration");
    auto *cycleCountLabel = new QLabel("Cycle count");
    auto *fpsLabel = new QLabel("Vid FPS");
    auto *aspectLabel = new QLabel("Vid min container width");
    m_cycleDuration = new QDoubleSpinBox();
    m_cycleDuration->setValue(20);
    m_cycleDuration->setMinimum(1);
    m_cycleDuration->setMaximum(60);
    m_cycleDuration->setSingleStep(1);
    m_cycleCount = new QSpinBox();
    m_cycleCount->setValue(1);
    m_cycleCount->setMaximum(100);
    m_cycleCount->setMinimum(1);
    m_cycleCount->setSingleStep(1);
    m_vidFPS = new QSpinBox();
    m_vidFPS->setValue(30);
    m_vidFPS->setMinimum(20);
    m_vidFPS->setMaximum(120);
    m_vidFPS->setSingleStep(5);
    m_vidMinAspectSize = new QDoubleSpinBox();
    m_vidMinAspectSize->setValue(30);
    m_vidMinAspectSize->setMinimum(1);
    m_vidMinAspectSize->setMaximum(5000);
    m_vidMinAspectSize->setSingleStep(5);
    vLayout->addWidget(videoLabel);
    vLayout->addWidget(btnStartVid);
    vLayout->addWidget(cycleLabel);
    vLayout->addWidget(m_cycleDuration);
    vLayout->addWidget(cycleCountLabel);
    vLayout->addWidget(m_cycleCount);
    vLayout->addWidget(fpsLabel);
    vLayout->addWidget(m_vidFPS);
    vLayout->addWidget(aspectLabel);
    vLayout->addWidget(m_vidMinAspectSize);

    connect(btnStartVid, &QPushButton::clicked, this, [this]() {
        std::cout << "vid button clicked :)" << std::endl;
        if (!m_relPtr) return;

        auto startContainer = m_relPtr->getBoundingBox();
        double area = startContainer->area();
        double startWidth = startContainer->width();
        double startHeight = startContainer->height();

        int fps = m_vidFPS->value();
        double cycleDuration = m_cycleDuration->value();
        int maxCycles = m_cycleCount->value();

        int frameCount = static_cast<int>(cycleDuration * fps);
        if (fps <= 0 || frameCount < 4 || maxCycles <= 0) return;

        double frameTime = 1.0 / static_cast<double>(fps);
        int intervalMs = static_cast<int>(frameTime * 1000.0);

        auto aspectRatios = std::make_shared<std::vector<std::pair<double, double> > >();


        double startW = 666;
        double startH = 666.0;

        double p1W = 666.0;
        double p1H = 60.0;

        double p2W = 200.0;
        double p2H = 200.0;

        double p3W = 60.0;
        double p3H = 666.0;

        int totalFrames = frameCount;
        int segmentFrames = totalFrames / 4;
        if (segmentFrames <= 0) return;

        // cubic ease-in-out
        auto easeInOutCubic = [](double t) {
            if (t < 0.5) {
                return 4.0 * t * t * t;
            } else {
                double u = -2.0 * t + 2.0;
                return 1.0 - (u * u * u) / 2.0;
            }
        };

        // squared ease-in-out
        auto easeInOutQuadratic = [](double t) {
            if (t < 0.5) {
                return 4.0 * t * t;
            } else {
                double u = -2.0 * t + 2.0;
                return 1.0 - (u * u) / 2.0;
            }
        };

        auto addSegment = [&](double w0, double h0, double w1, double h1, int frames, bool includeStart) {
            int startIndex = includeStart ? 0 : 1;
            for (int i = startIndex; i <= frames; ++i) {
                double t = static_cast<double>(i) / static_cast<double>(frames);
                double te = t;//easeInOutQuadratic(t);

                double w = w0 + te * (w1 - w0);
                double h = h0 + te * (h1 - h0);

                aspectRatios->push_back({w, h});
            }
        };

        // 100x100 -> 30x333
        addSegment(startW, startH, p1W, p1H, segmentFrames, true);

        // 30x333 -> 333x333
        addSegment(p1W, p1H, p2W, p2H, segmentFrames, false);

        // 333x333 -> 333x30
        addSegment(p2W, p2H, p3W, p3H, segmentFrames, false);

        // 333x30 -> 100x100
        addSegment(p3W, p3H, startW, startH, segmentFrames, false);

        std::filesystem::create_directories("data/frames");

        // SVG export using CartoCrow renderer
        auto exportFrameSvg = [this](int frameNumber) {
            std::ostringstream name;
            name << "data/frames/frame_"
                    << std::setw(5) << std::setfill('0')
                    << frameNumber << ".svg";

            cartocrow::renderer::SvgRenderer svg;

            if (m_cartogramType == RECTANGULAR_CARTOGRAM && m_rectPainting) {
                svg.addPainting(m_rectPainting, "cartogram");
            } else if (m_cartogramType == DEMERS_CARTOGRAM && m_demersPainting) {
                svg.addPainting(m_demersPainting, "cartogram");
            } else if (m_cartogramType == DORLING_CARTOGRAM && m_dorlingPainting) {
                svg.addPainting(m_dorlingPainting, "cartogram");
            }

            if (m_showREL && m_showREL->isChecked() && m_relPainting) {
                svg.addPainting(m_relPainting, "rel");
            }

            svg.save(name.str());
        };

        auto timer = new QTimer(this);

        auto cycle = std::make_shared<int>(0);
        auto frame = std::make_shared<int>(0);
        auto globalFrame = std::make_shared<int>(0);

        connect(timer, &QTimer::timeout, this,
                [this, timer, aspectRatios, cycle, frame, globalFrame, maxCycles, exportFrameSvg]() {
                    if (!m_relPtr || aspectRatios->empty()) {
                        timer->stop();
                        timer->deleteLater();
                        return;
                    }

                    if (*cycle >= maxCycles) {
                        timer->stop();
                        timer->deleteLater();
                        return;
                    }

                    const auto &[w, h] = (*aspectRatios)[*frame];
                    m_relPtr->setBoundingBox(BoundingBox{0, w, -h, 0});
                    setCartogramFromREL();

                    exportFrameSvg(*globalFrame);
                    ++(*globalFrame);

                    ++(*frame);
                    if (*frame >= static_cast<int>(aspectRatios->size())) {
                        *frame = 0;
                        ++(*cycle);
                    }
                });

        timer->start(intervalMs);
    });
}

RectangularCartogramDemo::RectangularCartogramDemo() {
    setWindowTitle("RectangularCartogramDemo");

    m_renderer = new GeometryWidget();
    m_renderer->setDrawAxes(false);
    setCentralWidget(m_renderer);
    m_tabs = new QTabWidget();

    auto *dockWidget = new QDockWidget(this);
    addDockWidget(Qt::RightDockWidgetArea, dockWidget);
    dockWidget->setWidget(m_tabs);

    addGeneralTab();
    addDorlingTab();
    addChoroplethTab();
    addVideoTab();
}

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);
    RectangularCartogramDemo demo;
    demo.show();
    return app.exec();
}
