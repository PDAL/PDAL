#include "StacIndexBuilder.hpp"
#include "ArrowRebuild.hpp"

#include <kernels/private/tindex/Dataset.hpp>
#include <pdal/util/private/JsonSupport.hpp>

namespace pdal
{
namespace tindex
{

#ifdef PDAL_HAVE_OGR_PARQUET
StacIndexBuilder::StacIndexBuilder(const Args& args, const std::string& pcType,
    bool statistics, std::string fieldsJson, const std::string& assignSrs)
    : TIndexProcessor(args, "assets.data.href", "proj:wkt2", "Parquet", "EPSG:4326", assignSrs),
      m_writeStats(statistics)
{
#if GDAL_VERSION_NUM <= GDAL_COMPUTE_VERSION(3,9,0)
    throw TIndexError("STAC GeoParquet support requires GDAL 3.9.0 or later");
#endif
    // Add STAC-specific fields
    m_srsField = m_dataset->defineField("proj:projjson", OFTString, OFSTJSON);
    m_datetimeField = m_dataset->defineField("datetime", OFTDateTime);
    m_idField = m_dataset->defineField("id", OFTString);
    m_pcCountField = m_dataset->defineField("pc:count", OFTInteger64);
    m_pcEncodingField = m_dataset->defineField("pc:encoding", OFTString);
    m_pcSchemasField = m_dataset->defineField("pc:schemas", OFTString, OFSTJSON);
    // Optional fields that require filters.stats
    if (m_writeStats)
    {
        m_pcStatsField = m_dataset->defineField("pc:statistics", OFTString, OFSTJSON);
        m_projBboxField = m_dataset->defineField("proj:bbox", OFTRealList);
    }

    // Add static fields
    if (fieldsJson.size())
    {
        NL::json j;
        if (!Utils::parseJson(fieldsJson, j) || !j.is_object())
            throw TIndexError("Static fields must be a valid JSON object");

        for (auto& [key, value] : j.items())
            m_staticFields.push_back(m_dataset->defineField(key, value));
    }
    std::vector<std::string> extensions = { "https://stac-extensions.github.io/projection/v1.1.0/schema.json",
        "https://stac-extensions.github.io/pointcloud/v1.0.0/schema.json" };
    std::vector <std::string> assetRoles = { "data" };
    m_staticFields.push_back(m_dataset->defineField("stac_extensions", extensions));
    m_staticFields.push_back(m_dataset->defineField("assets.data.roles", assetRoles));
    m_staticFields.push_back(m_dataset->defineField("stac_version", STAC_VERSION));
    m_staticFields.push_back(m_dataset->defineField("pc:type", pcType));

    // Sort fields alphabetically for better structure
    m_dataset->sortFields();
}

FileInfoPtr StacIndexBuilder::makeFileInfo(const std::string& filename)
{
    return std::make_unique<StacFileInfo>(filename);
}

void StacIndexBuilder::fillFileInfo(FileInfoPtr& fileInfo)
{
    PipelineManager manager;
    manager.commonOptions() = m_commonOptions;
    manager.stageOptions() = m_stageOptions;

    Stage& reader = manager.makeReader(fileInfo->m_filename, "");
    Stage* stats(nullptr);
    if (m_writeStats)
        stats = &(manager.makeFilter("filters.stats", reader));

    // We have 4 cases here: fast or slow boundary, with and w/o stats.
    // Depending on the case (and what reader is used), the stacFileInfo fields
    // will be set differently.
    if (runBoundary(fileInfo, manager))
    {
        StacFileInfo& stacFileInfo = static_cast<StacFileInfo&>(*fileInfo);

        MetadataNode readerMeta = reader.getMetadata();
        // Only add stats metadata if a stats filter was added
        MetadataNode statsMeta;
        if (stats)
            statsMeta = stats->getMetadata();

        MetadataNode schema = 
            manager.pointTable().layout()->toMetadata().clone("schema");
        // Schema may not exist if fastBoundary was run; already added to 
        // the StacFileInfo in that case.
        if (schema)
            stacFileInfo.addSchema(schema);
        stacFileInfo.addMetadata(readerMeta, statsMeta);
    }
}

bool StacIndexBuilder::fastBoundary(PipelineManager& manager, FileInfoPtr& fileInfo)
{
    StacFileInfo& stacFileInfo = static_cast<StacFileInfo&>(*fileInfo);

    // always preview the reader only
    QuickInfo qi = manager.stages().front()->preview();
    if (!qi.valid())
        return false;

    stacFileInfo.m_boundary = qi.m_bounds.to2d().toWKT();
    if (!qi.m_srs.empty())
        stacFileInfo.m_srs = qi.m_srs.getWKT();
    stacFileInfo.m_gridHeight = 0.0;

    // Get the point count from quickInfo. If filters.stats is run, will
    // be overwritten with the value from the filter metadata.
    stacFileInfo.m_count = qi.m_pointCount;

    // If the manager isn't executed, dimensions won't be in the layout, so we 
    // have to make a schema from the dimension names.
    // Structure copied from PointLayout::toMetadata()
    MetadataNode root("schema");
    for (std::string& dimName : qi.m_dimNames)
    {
        MetadataNode dim("dimensions");
        dim.add("name", dimName);
        Dimension::Id id = Dimension::id(dimName);
        Dimension::Type t = Dimension::defaultType(id);
        dim.add("type", Dimension::toName(Dimension::base(t)));
        dim.add("size", Dimension::size(t));
        root.addList(dim);
    }
    stacFileInfo.addSchema(root);

    // If the optional stats filter was added in fillFileInfo, we still need 
    // to execute the whole thing in order to get stats metadata.
    // There is another reference to the stats stage in fillFileInfo(), and 
    // the metadata gets extracted there.
    if (m_writeStats)
    {
        // If fastBoundary is run after a slowBoundary failure, we can't rerun the manager.
        // Get the second stage, which is stats, since there might be a third (hexbin).
        PointTable table;
        Stage* stage = manager.stages()[1];
        stage->prepare(table);
        stage->execute(table);
    }

    return true;
}

void StacIndexBuilder::createExtraFields(const FileInfoPtr& fileInfo,
    Feature& feature)
{
    StacFileInfo& stacFileInfo = static_cast<StacFileInfo&>(*fileInfo);

    for (auto& field : m_staticFields)
        feature.setField(field);

    feature.setField(m_idField, FileUtils::getFilename(stacFileInfo.m_filename));
    feature.setField(m_srsField, SpatialReference(stacFileInfo.m_srs).getPROJJSON());
    feature.setField(m_pcCountField, stacFileInfo.m_count);
    feature.setField(m_pcEncodingField, stacFileInfo.m_encoding);
    feature.setField(m_datetimeField, stacFileInfo.datetime());
    feature.setField(m_pcSchemasField, stacFileInfo.schemas());
    if (m_writeStats)
    {
        feature.setField(m_pcStatsField, stacFileInfo.statistics());
        feature.setField(m_projBboxField, stacFileInfo.bbox());
    }
}

// Final step - reinterprets fields that are supposed to be struct type using
// libarrow, then overwrites the OGR-created file
void StacIndexBuilder::finalize(const std::string& filename)
{
    nestFieldsToStruct(filename);
}

#endif // PDAL_HAVE_OGR_PARQUET
} // namespace pdal
} // namespace tindex
