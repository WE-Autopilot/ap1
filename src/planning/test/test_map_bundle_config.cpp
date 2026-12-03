#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include "ap1/planning/map/map_bundle_config.hpp"

namespace fs = std::filesystem;
using ap1::planning::map::MapBundleConfig;
using ap1::planning::map::ProjectorType;

class MapBundleConfigTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fixture_dir_ = fs::path(TEST_FIXTURE_DIR) / "test_map_bundle";
        temp_dir_ = fs::temp_directory_path() /
                    ("ap1_map_bundle_config_test_" +
                     std::to_string(
                         std::hash<std::string>{}(
                             ::testing::UnitTest::GetInstance()->current_test_info()->name())));
        fs::remove_all(temp_dir_);
        fs::create_directories(temp_dir_);
    }

    void TearDown() override
    {
        fs::remove_all(temp_dir_);
    }

    void writeFile(const fs::path& path, const std::string& content)
    {
        std::ofstream out(path);
        out << content;
    }

    fs::path fixture_dir_;
    fs::path temp_dir_;
};

TEST_F(MapBundleConfigTest, LoadsLocalFixtureBundle)
{
    const auto cfg = MapBundleConfig::fromDirectory(fixture_dir_);
    EXPECT_EQ(cfg.projector_type, ProjectorType::Local);
    EXPECT_EQ(cfg.osm_path, fixture_dir_ / "map.osm");
    EXPECT_EQ(cfg.projector_yaml_path, fixture_dir_ / "map_projector.yaml");
    EXPECT_FALSE(cfg.map_origin.has_value());
}

TEST_F(MapBundleConfigTest, SupportsFallbackMapProjectorInfoYaml)
{
    writeFile(temp_dir_ / "map.osm", "<osm version='0.6'/>");
    writeFile(temp_dir_ / "map_projector_info.yaml", "projector_type: Local\n");

    const auto cfg = MapBundleConfig::fromDirectory(temp_dir_);
    EXPECT_EQ(cfg.projector_type, ProjectorType::Local);
    EXPECT_EQ(cfg.projector_yaml_path, temp_dir_ / "map_projector_info.yaml");
}

TEST_F(MapBundleConfigTest, ParsesLocalCartesianWithOrigin)
{
    writeFile(temp_dir_ / "map.osm", "<osm version='0.6'/>");
    writeFile(
        temp_dir_ / "map_projector.yaml",
        "projector_type: LocalCartesian\n"
        "map_origin:\n"
        "  latitude: 43.0096\n"
        "  longitude: -81.2737\n"
        "  altitude: 250.5\n");

    const auto cfg = MapBundleConfig::fromDirectory(temp_dir_);
    EXPECT_EQ(cfg.projector_type, ProjectorType::LocalCartesian);
    ASSERT_TRUE(cfg.map_origin.has_value());
    EXPECT_DOUBLE_EQ(cfg.map_origin->latitude, 43.0096);
    EXPECT_DOUBLE_EQ(cfg.map_origin->longitude, -81.2737);
    EXPECT_DOUBLE_EQ(cfg.map_origin->altitude, 250.5);
}

TEST_F(MapBundleConfigTest, ParsesUtmWithDefaultAltitude)
{
    writeFile(temp_dir_ / "map.osm", "<osm version='0.6'/>");
    writeFile(
        temp_dir_ / "map_projector.yaml",
        "projector_type: UTM\n"
        "map_origin:\n"
        "  latitude: 43.0096\n"
        "  longitude: -81.2737\n");

    const auto cfg = MapBundleConfig::fromDirectory(temp_dir_);
    EXPECT_EQ(cfg.projector_type, ProjectorType::UTM);
    ASSERT_TRUE(cfg.map_origin.has_value());
    EXPECT_DOUBLE_EQ(cfg.map_origin->altitude, 0.0);
}

TEST_F(MapBundleConfigTest, ThrowsOnMissingDirectoryOrFiles)
{
    EXPECT_THROW(
        MapBundleConfig::fromDirectory(temp_dir_ / "does_not_exist"),
        std::runtime_error);

    writeFile(temp_dir_ / "map_projector.yaml", "projector_type: Local\n");
    EXPECT_THROW(MapBundleConfig::fromDirectory(temp_dir_), std::runtime_error);

    fs::remove(temp_dir_ / "map_projector.yaml");
    writeFile(temp_dir_ / "map.osm", "<osm version='0.6'/>");
    EXPECT_THROW(MapBundleConfig::fromDirectory(temp_dir_), std::runtime_error);
}

TEST_F(MapBundleConfigTest, ThrowsOnMissingOriginForNonLocalProjector)
{
    writeFile(temp_dir_ / "map.osm", "<osm version='0.6'/>");
    writeFile(temp_dir_ / "map_projector.yaml", "projector_type: LocalCartesian\n");
    EXPECT_THROW(MapBundleConfig::fromDirectory(temp_dir_), std::runtime_error);

    writeFile(temp_dir_ / "map_projector.yaml", "projector_type: UTM\n");
    EXPECT_THROW(MapBundleConfig::fromDirectory(temp_dir_), std::runtime_error);
}

TEST_F(MapBundleConfigTest, ThrowsOnInvalidProjectorType)
{
    writeFile(temp_dir_ / "map.osm", "<osm version='0.6'/>");
    writeFile(temp_dir_ / "map_projector.yaml", "projector_type: MGRS\n");
    EXPECT_THROW(MapBundleConfig::fromDirectory(temp_dir_), std::runtime_error);
}
