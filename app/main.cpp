#include <Urho3D/Core/Context.h>
#include <Urho3D/Core/CoreEvents.h>
#include <Urho3D/Engine/Application.h>
#include <Urho3D/Engine/EngineDefs.h>
#include <Urho3D/Graphics/Camera.h>
#include <Urho3D/Graphics/Light.h>
#include <Urho3D/Graphics/Material.h>
#include <Urho3D/Graphics/Technique.h>
#include <Urho3D/Graphics/TextureCube.h>
#include <Urho3D/Math/Matrix3x4.h>
#include <Urho3D/Graphics/Model.h>
#include <Urho3D/Graphics/Octree.h>
#include <Urho3D/Graphics/Renderer.h>
#include <Urho3D/Graphics/StaticModel.h>
#include <Urho3D/Graphics/Viewport.h>
#include <Urho3D/Graphics/Zone.h>
#include <Urho3D/Input/Input.h>
#include <Urho3D/IO/FileSystem.h>
#include <Urho3D/IO/MountedExternalMemory.h>
#include <Urho3D/IO/VectorBuffer.h>
#include <Urho3D/IO/VirtualFileSystem.h>
#include <Urho3D/RenderPipeline/RenderPipeline.h>
#include <Urho3D/Resource/Image.h>
#include <Urho3D/Resource/ImageCube.h>
#include <Urho3D/Resource/JSONFile.h>
#include <Urho3D/Resource/JSONValue.h>
#include <Urho3D/Resource/ResourceCache.h>
#include <Urho3D/Scene/PrefabReference.h>
#include <Urho3D/Scene/PrefabResource.h>
#include <Urho3D/Scene/Scene.h>
#include <Urho3D/UI/Button.h>
#include <Urho3D/UI/Font.h>
#include <Urho3D/UI/Text.h>
#include <Urho3D/UI/UI.h>
#include <Urho3D/UI/UIElement.h>
#include <Urho3D/UI/UIEvents.h>
#include <Urho3D/UI/Window.h>
#include <Urho3D/Utility/GLTFImporter.h>
#include <rd3_bridge.h>
#include "rbfx_driving_device.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using namespace Urho3D;

namespace
{
enum class AppState { MainMenu, Driving, Paused, Results };

struct CarVisual
{
    Node* root{};
    float bodyDrop{};
    std::array<Node*, 4> wheels{};
    std::array<Vector3, 4> centers{};
    // Pack direct-node mode drives the original WHEEL_* nodes with world transforms.
    bool worldDrive{};

    void Apply(const Rd3Snapshot& state) const
    {
        const Vector3 position(state.position[0], state.position[1], state.position[2]);
        const Quaternion rotation(state.rotation[3], state.rotation[0], state.rotation[1], state.rotation[2]);
        const Vector3 rootPosition = position - (rotation * Vector3::UP) * bodyDrop;
        root->SetPosition(rootPosition);
        root->SetRotation(rotation);
        constexpr float radiansToDegrees = 57.2957795131f;
        for (unsigned i = 0; i < wheels.size(); ++i)
        {
            const Quaternion steering(state.wheel_steer[i] * radiansToDegrees, Vector3::UP);
            const Quaternion spin(state.wheel_spin[i] * radiansToDegrees, Vector3::RIGHT);
            const Quaternion wheelRotation = steering * spin;
            if (worldDrive)
            {
                const Vector3 wheelPosition = rootPosition + rotation *
                    (centers[i] + Vector3::UP * state.wheel_compression[i]);
                wheels[i]->SetWorldPosition(wheelPosition);
                wheels[i]->SetWorldRotation(rotation * wheelRotation);
            }
            else
            {
                wheels[i]->SetPosition(centers[i] + Vector3::UP * state.wheel_compression[i]);
                wheels[i]->SetRotation(wheelRotation);
            }
        }
    }
};
enum class CameraMode { Chase, Close, Far };

float ExpSmoothing(float rate, float dt)
{
    return 1.0f - std::exp(-rate * std::clamp(dt, 0.0f, 0.1f));
}

// Debug switches follow the documented "=1" semantics: only 1/true/yes enable.
bool EnvFlag(const char* name)
{
    const char* value = std::getenv(name);
    if (!value || !*value)
        return false;
    const std::string_view text(value);
    return text == "1" || text == "true" || text == "yes";
}

float AngleDelta(float from, float to)
{
    constexpr float pi = 3.14159265358979323846f;
    constexpr float tau = 2.0f * pi;
    float delta = std::fmod(to - from, tau);
    if (delta > pi)
        delta -= tau;
    else if (delta <= -pi)
        delta += tau;
    return delta;
}

class Rd3Application final : public Application
{
public:
    explicit Rd3Application(Context* context) : Application(context) {}
    ~Rd3Application() override = default;

    void Setup() override
    {
        engineParameters_[EP_WINDOW_TITLE] = "RD3 — rbfx driving prototype";
        engineParameters_[EP_WINDOW_WIDTH] = 1280;
        engineParameters_[EP_WINDOW_HEIGHT] = 720;
        engineParameters_[EP_FULL_SCREEN] = false;
        engineParameters_[EP_BORDERLESS] = false;
        engineParameters_[EP_WINDOW_MAXIMIZE] = false;
        engineParameters_[EP_WINDOW_RESIZABLE] = true;
        engineParameters_[EP_RESOURCE_PREFIX_PATHS] = std::getenv("RBFX_CORE_DATA")
            ? std::getenv("RBFX_CORE_DATA") : "third_party/rbfx/bin";
    }

    void Start() override
    {
        const char* root = std::getenv("RD3_ASSETS");
        if (!root || !*root)
        {
            ErrorExit("RD3_ASSETS must point to an asset pack directory or the legacy baked/ directory");
            return;
        }
        if (rd3_abi_version() != 1 || rd3_snapshot_size() != sizeof(Rd3Snapshot) ||
            rd3_race_snapshot_size() != sizeof(Rd3RaceSnapshot) ||
            rd3_car_model_layout_size() != sizeof(Rd3CarModelLayout))
        {
            ErrorExit("RD3 bridge ABI mismatch; rebuild bridge and application together");
            return;
        }
        std::vector<std::filesystem::path> packRoots;
        std::string assetList;
        for (const std::string& part : SplitAssetList(root))
        {
            if (part.empty())
            {
                ErrorExit("RD3_ASSETS contains an empty asset root");
                return;
            }
            std::error_code assetPathError;
            const auto canonicalRoot = std::filesystem::canonical(part, assetPathError);
            if (assetPathError)
            {
                ErrorExit(ea::string("Could not resolve RD3 simulation asset root: ") + part.c_str());
                return;
            }
            packRoots.push_back(canonicalRoot);
            if (!assetList.empty())
                assetList += PackListSeparator();
            assetList += canonicalRoot.string();
        }
        if (packRoots.empty())
        {
            ErrorExit("RD3_ASSETS is empty");
            return;
        }
        std::error_code packError;
        bool isAssetPack = true;
        for (const auto& packRoot : packRoots)
        {
            if (!std::filesystem::is_regular_file(packRoot / "pack.toml", packError))
            {
                isAssetPack = false;
                break;
            }
        }
        if (packRoots.size() > 1 && !isAssetPack)
        {
            ErrorExit("When RD3_ASSETS lists multiple roots, each root must be an asset pack");
            return;
        }
        assetRoot_ = assetList;
        trackId_ = isAssetPack ? PACK_TRACK_ID : TRACK_ID;
        raceMode_ = EnvFlag("RD3_RACE");

        scene_ = new Scene(context_);
        scene_->CreateComponent<Octree>();
        SetupLighting();

        std::filesystem::path renderRoot;
        if (const char* overrideRoot = std::getenv("RD3_RENDER_ASSETS"))
            renderRoot = overrideRoot;
        else if (isAssetPack)
        {
            // Packs carry simulation data only; visual manifests and GLBs live
            // in the decompiled tree next to the repository's packs/ directory.
            const auto fallback = packRoots.front().parent_path().parent_path() /
                "assets/rd3/decompiled";
            std::error_code fallbackError;
            if (!std::filesystem::is_directory(fallback, fallbackError))
            {
                ErrorExit("Could not locate the decompiled visual tree next to the asset pack; set RD3_RENDER_ASSETS");
                return;
            }
            renderRoot = fallback;
        }
        else
        {
            renderRoot = packRoots.front();
            if (renderRoot.filename() == "baked")
                renderRoot = renderRoot.parent_path() / "decompiled";
        }
        std::error_code pathError;
        renderRoot = std::filesystem::canonical(renderRoot, pathError);
        if (pathError)
        {
            ErrorExit(ea::string("Could not resolve render asset root: ") + renderRoot.string().c_str());
            return;
        }
        if (isAssetPack)
        {
            for (const auto& packRoot : packRoots)
            {
                if (renderRoot == packRoot)
                {
                    ErrorExit("RD3_RENDER_ASSETS must point to the decompiled visual tree when RD3_ASSETS is an asset pack");
                    return;
                }
            }
        }
        renderRoot_ = renderRoot;
        if (!LoadCarCatalog(renderRoot))
            return;
        if (const char* requested = std::getenv("RD3_CAR"); requested && *requested)
        {
            const std::string id(requested);
            auto found = std::find(availableCars_.begin(), availableCars_.end(), id);
            if (found == availableCars_.end())
            {
                ErrorExit(ea::string("RD3_CAR is not present in the available car catalog: ") + requested);
                return;
            }
            selectedCarId_ = id;
            selectedCarIndex_ = static_cast<size_t>(std::distance(availableCars_.begin(), found));
        }
        std::vector<std::filesystem::path> trackChunks;
        std::filesystem::path carModel;
        bool carModelFromPack = false;
        if (!ValidateAssetPair(assetRoot_, renderRoot, trackId_.c_str(), selectedCarId_.c_str()) ||
            !ResolveTrackChunks(renderRoot, TRACK_ID, trackChunks) ||
            !ResolveCarModel(renderRoot, selectedCarId_.c_str(), carModel, carModelFromPack))
            return;
        if (!ImportTrackChunks(renderRoot, trackChunks) ||
            !ImportCar(carModel, selectedCarId_.c_str(), carModelFromPack, cars_.back()))
            return;
        carSlotIds_[RD3_RACE_CARS - 1] = selectedCarId_;

        cameraNode_ = scene_->CreateChild("Camera");
        camera_ = cameraNode_->CreateComponent<Camera>();
        camera_->SetNearClip(0.1f);
        camera_->SetFarClip(10000.0f);
        camera_->SetFov(cameraFovBase_);
        GetSubsystem<Renderer>()->SetViewport(0, new Viewport(context_, scene_, camera_));

        BuildUi();
        if (!ResetSession())
            return;
        // Debug aid: RD3_AUTOSTART=1 skips the title screen (screenshot runs).
        SetState(EnvFlag("RD3_AUTOSTART") ? AppState::Driving : AppState::MainMenu);
        SubscribeToEvent(E_UPDATE, URHO3D_HANDLER(Rd3Application, HandleUpdate));
        GetSubsystem<Input>()->SetMouseVisible(true);
    }

private:
    static constexpr const char* TRACK_ID = "don1/rai";
    static constexpr const char* PACK_TRACK_ID = "don1_rai";
    static constexpr const char* DEFAULT_CAR_ID = "45gt";

    static char PackListSeparator()
    {
        return std::filesystem::path::preferred_separator == '\\' ? ';' : ':';
    }

    static std::vector<std::string> SplitAssetList(std::string_view spec)
    {
        const char separator = PackListSeparator();
        std::vector<std::string> parts;
        size_t begin = 0;
        while (true)
        {
            const size_t end = spec.find(separator, begin);
            if (end == std::string_view::npos)
            {
                parts.emplace_back(spec.substr(begin));
                break;
            }
            parts.emplace_back(spec.substr(begin, end - begin));
            begin = end + 1;
        }
        return parts;
    }

    static bool IsPackSpec(const std::string& spec)
    {
        const auto parts = SplitAssetList(spec);
        if (parts.empty())
            return false;
        for (const std::string& part : parts)
        {
            if (part.empty())
                return false;
            std::error_code ec;
            if (!std::filesystem::is_regular_file(std::filesystem::path(part) / "pack.toml", ec))
                return false;
        }
        return true;
    }

    bool ResetSession()
    {
        steering_.Reset();
        drivingDevice_.reset(); // Explicit session restart rebinds a reconnected device.
        ResetCameraRig();
        Rd3SteeringInfo steeringInfo{};
        if (rd3_steering_info_size() != sizeof(steeringInfo) ||
            rd3_car_steering_info(assetRoot_.c_str(), selectedCarId_.c_str(), &steeringInfo) != 0)
            return AssetErrorExit("Could not read vehicle steering limits");
        const float degrees = 180.0f / M_PI;
        std::printf("%s steering: reference +/-%.2f deg, right-lock FL %.2f FR %.2f deg (asset-derived, not verified real-car data)\n",
            selectedCarId_.c_str(), steeringInfo.max_reference_rad * degrees,
            steeringInfo.full_right_fl_rad * degrees, steeringInfo.full_right_fr_rad * degrees);
        hudPanel_->SetMinSize(560, raceMode_ ? 164 : 46);
        hudPanel_->SetSize(560, raceMode_ ? 164 : 46);
        if (raceMode_)
        {
            race_.reset(rd3_race_create_for_car(assetRoot_.c_str(), trackId_.c_str(), 3, selectedCarId_.c_str()));
            Rd3RaceSnapshot initial{};
            if (!race_ || rd3_race_snapshot(race_.get(), &initial) != 0)
            {
                ErrorExit(ea::string("Could not initialize race: ") + rd3_last_error());
                return false;
            }
            session_.reset();
            if (initial.player_index != RD3_RACE_CARS - 1)
                return AssetErrorExit("Unexpected player grid slot");
            // Slot IDs are cached across restarts; only changed cars are reimported.
            for (unsigned i = 0; i < RD3_RACE_CARS; ++i)
            {
                const ea::string id(initial.cars[i].car_id);
                if (!EnsureCarVisual(i, id))
                    return false;
                cars_[i].root->SetEnabledRecursive(true);
            }
            return ApplyRaceSnapshot(initial, 0.0f);
        }

        race_.reset();
        for (unsigned i = 0; i < RD3_RACE_CARS; ++i)
            if (cars_[i].root)
                cars_[i].root->SetEnabledRecursive(false);
        if (!EnsureCarVisual(RD3_RACE_CARS - 1, selectedCarId_.c_str()))
            return false;
        cars_.back().root->SetEnabledRecursive(true);
        session_.reset(rd3_create(assetRoot_.c_str(), trackId_.c_str(), selectedCarId_.c_str()));
        Rd3Snapshot initial{};
        if (!session_ || rd3_snapshot(session_.get(), &initial) != 0)
        {
            ErrorExit(ea::string("Could not initialize session: ") + rd3_last_error());
            return false;
        }
        ApplySnapshot(initial, 0.0f);
        return true;
    }

    bool EnsureCarVisual(unsigned slot, const ea::string& carId)
    {
        if (slot >= RD3_RACE_CARS || carId.empty())
            return false;
        const std::string id(carId.c_str());
        if (cars_[slot].root && carSlotIds_[slot] == id)
            return true;
        if (cars_[slot].root)
        {
            cars_[slot].root->Remove();
            cars_[slot] = CarVisual{};
            carSlotIds_[slot].clear();
        }
        std::filesystem::path model;
        bool modelFromPack = false;
        if (!ValidateAssetPair(assetRoot_, renderRoot_, trackId_.c_str(), carId) ||
            !ResolveCarModel(renderRoot_, carId, model, modelFromPack) ||
            !ImportCar(model, carId, modelFromPack, cars_[slot]))
        {
            if (cars_[slot].root)
            {
                cars_[slot].root->Remove();
                cars_[slot] = CarVisual{};
            }
            carSlotIds_[slot].clear();
            return false;
        }
        carSlotIds_[slot] = id;
        return true;
    }

    bool LoadCarCatalog(const std::filesystem::path& renderRoot)
    {
        availableCars_.clear();
        JSONValue root;
        if (!ReadJson(renderRoot / "manifest.json", root))
            return false;
        if (!root.Get("cars").IsArray())
            return AssetErrorExit("Root manifest has no car list");
        std::vector<std::string> renderCars;
        for (const JSONValue& car : root.Get("cars").GetArray())
        {
            if (!car.IsObject())
                continue;
            const ea::string id = car.Get("carId").GetString();
            if (id.empty() || !car.Get("glbs").IsArray())
                continue;
            const auto& glbs = car.Get("glbs").GetArray();
            if (glbs.empty() || !glbs.front().Get("path").IsString())
                continue;
            const ea::string modelRel = glbs.front().Get("path").GetString();
            if (!IsSafeRelativePath(modelRel))
                continue;
            const auto modelPath = renderRoot / modelRel.c_str();
            std::error_code existsEc;
            if (!std::filesystem::is_regular_file(modelPath, existsEc) ||
                !IsPathWithinRoot(renderRoot, modelPath))
                continue;
            renderCars.emplace_back(id.c_str());
        }
        std::sort(renderCars.begin(), renderCars.end());
        renderCars.erase(std::unique(renderCars.begin(), renderCars.end()), renderCars.end());

        std::vector<std::string> catalog;
        if (IsPackSpec(assetRoot_))
        {
            std::vector<char> idsBuffer(65536);
            const int32_t written = rd3_pack_car_ids(assetRoot_.c_str(),
                idsBuffer.data(), idsBuffer.size());
            if (written < 0)
                return AssetErrorExit(ea::string("Could not list cars in simulation asset pack: ") + rd3_last_error());
            std::vector<std::string> packIds;
            const std::string idsText(idsBuffer.data(), static_cast<size_t>(written));
            size_t begin = 0;
            while (begin < idsText.size())
            {
                const size_t end = idsText.find('\n', begin);
                const std::string id = idsText.substr(begin,
                    end == std::string::npos ? std::string::npos : end - begin);
                if (!id.empty())
                    packIds.push_back(id);
                if (end == std::string::npos)
                    break;
                begin = end + 1;
            }
            for (const std::string& id : packIds)
            {
                // A pack car may use either a pack-provided model.glb or a
                // legacy decompiled model from the render manifest.
                if (std::binary_search(renderCars.begin(), renderCars.end(), id))
                {
                    catalog.push_back(id);
                    continue;
                }
                std::vector<char> modelBuffer(8192);
                const int32_t resolved = rd3_pack_car_model(assetRoot_.c_str(), id.c_str(),
                    modelBuffer.data(), modelBuffer.size());
                if (resolved < 0)
                    return AssetErrorExit(ea::string("Could not resolve pack car model for ") +
                        id.c_str() + ": " + rd3_last_error());
                if (resolved != 1)
                    continue;
                std::error_code existsEc;
                if (!std::filesystem::is_regular_file(std::filesystem::path(modelBuffer.data()), existsEc))
                    continue;
                catalog.push_back(id);
            }
        }
        else
            catalog = renderCars;
        std::sort(catalog.begin(), catalog.end());
        catalog.erase(std::unique(catalog.begin(), catalog.end()), catalog.end());
        availableCars_ = std::move(catalog);
        if (availableCars_.empty())
            return AssetErrorExit("No selectable car models found in the pack/render catalogs");
        selectedCarId_ = DEFAULT_CAR_ID;
        auto selected = std::find(availableCars_.begin(), availableCars_.end(), selectedCarId_);
        if (selected == availableCars_.end())
        {
            selectedCarId_ = availableCars_.front();
            selected = availableCars_.begin();
        }
        selectedCarIndex_ = static_cast<size_t>(std::distance(availableCars_.begin(), selected));
        URHO3D_LOGINFO("Loaded {} selectable car models", availableCars_.size());
        return true;
    }

    TextureCube* CreateSkyEnvironment(const Vector3& toSun)
    {
        // A small, single-shot reflection source for the overcast track. The
        // bright horizon and dark ground give curved panels a readable edge.
        constexpr int size = 128;
        Image strip(context_);
        if (!strip.SetSize(size * MAX_CUBEMAP_FACES, size, 4))
            return nullptr;
        const Color horizon(0.73f, 0.76f, 0.80f);
        const Color zenith(0.36f, 0.43f, 0.53f);
        const Color ground(0.17f, 0.16f, 0.16f);
        for (int face = 0; face < MAX_CUBEMAP_FACES; ++face)
        {
            for (int y = 0; y < size; ++y)
            {
                for (int x = 0; x < size; ++x)
                {
                    const Vector2 uv((x + 0.5f) / size, (y + 0.5f) / size);
                    const Vector3 dir = ImageCube::ProjectUVOnCube(static_cast<CubeMapFace>(face), uv).Normalized();
                    const Color sky = horizon.Lerp(zenith, std::sqrt(std::max(dir.y_, 0.0f)));
                    const float glow = std::pow(std::max(dir.DotProduct(toSun), 0.0f), 32.0f);
                    const float blend = std::clamp(0.5f + dir.y_ * 32.0f, 0.0f, 1.0f);
                    strip.SetPixel(face * size + x, y, ground.Lerp(sky.Lerp(Color::WHITE, glow), blend));
                }
            }
        }

        // Use rbfx's synchronous cubemap loader: raw GPU uploads don't populate
        // the spherical harmonics used for the Zone's directional ambient light.
        VectorBuffer png;
        if (!strip.Save(png))
            return nullptr;
        auto memory = MakeShared<MountedExternalMemory>(context_, "rd3sky");
        const MountPointGuard guard(memory);
        memory->LinkMemory("env.png", MemoryBuffer(png));
        memory->LinkMemory("env.xml", R"(<cubemap>
            <image name="rd3sky://env.png" layout="horizontalnvidia" />
            <filter mode="trilinear" />
            <sh calculate="true" />
        </cubemap>)");
        return GetSubsystem<ResourceCache>()->GetResource<TextureCube>("rd3sky://env.xml");
    }

    void SetupLighting()
    {
        auto* pipeline = scene_->CreateComponent<RenderPipeline>();
        auto settings = pipeline->GetSettings();
        settings.renderBufferManager_.colorSpace_ = RenderPipelineColorSpace::LinearLDR;
        pipeline->SetSettings(settings);

        auto* zone = scene_->CreateChild("Zone")->CreateComponent<Zone>();
        zone->SetBoundingBox(BoundingBox(-5000.0f, 5000.0f));
        zone->SetAmbientColor(Color(0.54f, 0.58f, 0.64f));
        // Match the low cloud band of don1/rai, including gaps below the dome.
        zone->SetFogColor(Color(0.58f, 0.60f, 0.63f));
        zone->SetFogStart(350.0f);
        // The horizon terrain stretches almost to the 10 km far clip.
        zone->SetFogEnd(9500.0f);

        Node* lightNode = scene_->CreateChild("Sun");
        lightNode->SetDirection(Vector3(-0.4f, -1.0f, 0.2f));
        auto* sun = lightNode->CreateComponent<Light>();
        sun->SetLightType(LIGHT_DIRECTIONAL);
        sun->SetColor(Color(1.0f, 0.97f, 0.92f));
        sun->SetBrightness(0.78f);
        sun->SetCastShadows(!EnvFlag("RD3_NO_SHADOWS"));
        sun->SetShadowCascade(CascadeParameters(35.0f, 0.0f, 0.0f, 0.0f, 0.8f));
        sun->SetShadowBias(BiasParameters(0.00025f, 0.5f));

        if (!EnvFlag("RD3_NO_SKY_IBL"))
        {
            auto* cube = CreateSkyEnvironment(-lightNode->GetWorldDirection());
            if (cube && cube->GetSphericalHarmonics())
            {
                zone->SetAmbientColor(Color(0.39f, 0.41f, 0.44f));
                zone->SetZoneTexture(cube);
                zone->SetBackgroundBrightness(0.55f);
                URHO3D_LOGINFO("Sky IBL: {}px cube, {} mip levels, SH ambient", cube->GetWidth(), cube->GetLevels());
            }
            else
                URHO3D_LOGWARNING("Sky IBL unavailable; using constant ambient light");
        }
    }

    void BuildUi()
    {
        UI* ui = GetSubsystem<UI>();
        UIElement* root = ui->GetRoot();
        auto* cache = GetSubsystem<ResourceCache>();
        Font* font = cache->GetResource<Font>("Fonts/Anonymous Pro.ttf");
        if (auto* style = cache->GetResource<XMLFile>("UI/DefaultStyle.xml"))
            root->SetDefaultStyle(style);
        ui->SetUseScreenKeyboard(false);

        hudPanel_ = root->CreateChild<Window>();
        hudPanel_->SetName("DrivingHUD");
        hudPanel_->SetStyleAuto();
        hudPanel_->SetPosition(18, 18);
        hudPanel_->SetMinSize(520, raceMode_ ? 154 : 46);
        hud_ = hudPanel_->CreateChild<Text>();
        hud_->SetFont(font, 18);
        hud_->SetColor(Color(0.96f, 0.96f, 0.94f));
        hud_->SetPosition(12, 9);
        hudPanel_->SetVisible(false);

        mainMenu_ = CreatePanel("RD3", "Donington Park");
        mainMenu_->SetAlignment(HA_LEFT, VA_CENTER);
        mainMenu_->SetPosition(32, 0);
        AddCarSelector(mainMenu_);
        AddButton(mainMenu_, "Practice", URHO3D_HANDLER(Rd3Application, HandleStartPressed));
        AddButton(mainMenu_, "Race - 3 laps / 4 cars", URHO3D_HANDLER(Rd3Application, HandleRacePressed));
        AddButton(mainMenu_, "Quit", URHO3D_HANDLER(Rd3Application, HandleQuitPressed));
        auto* controls = mainMenu_->CreateChild<Text>();
        controls->SetStyleAuto();
        controls->SetFont(font, 14);
        controls->SetText("W throttle | S brake | A/D steer | Q/E shift\nSpace handbrake | C camera | Hold B look back\nR recover (race) | Esc pause");
        controls->SetTextAlignment(HA_CENTER);
        controls->SetColor(Color(0.78f, 0.80f, 0.82f));
        controls->SetMinSize(390, 66);

        pauseMenu_ = CreatePanel("Paused", "Driving is paused");
        AddButton(pauseMenu_, "Continue", URHO3D_HANDLER(Rd3Application, HandleContinuePressed));
        AddButton(pauseMenu_, "Restart session", URHO3D_HANDLER(Rd3Application, HandleRestartPressed));
        AddButton(pauseMenu_, "Main menu", URHO3D_HANDLER(Rd3Application, HandleMenuPressed));
        AddButton(pauseMenu_, "Quit", URHO3D_HANDLER(Rd3Application, HandleQuitPressed));
        resultsMenu_ = CreatePanel("Race finished", "Standings at player finish");
        resultsText_ = resultsMenu_->CreateChild<Text>();
        resultsText_->SetFont(font, 14);
        resultsText_->SetMinWidth(520);
        AddButton(resultsMenu_, "Race again", URHO3D_HANDLER(Rd3Application, HandleRestartPressed));
        AddButton(resultsMenu_, "Main menu", URHO3D_HANDLER(Rd3Application, HandleMenuPressed));
        resultsMenu_->SetVisible(false);
        mainMenu_->SetVisible(false);
        pauseMenu_->SetVisible(false);
    }

    Window* CreatePanel(const ea::string& title, const ea::string& subtitle)
    {
        UIElement* root = GetSubsystem<UI>()->GetRoot();
        auto* panel = root->CreateChild<Window>();
        panel->SetName(title + "Panel");
        panel->SetMinWidth(430);
        panel->SetLayout(LM_VERTICAL, 8, IntRect(22, 20, 22, 20));
        panel->SetAlignment(HA_CENTER, VA_CENTER);
        panel->SetStyleAuto();

        auto* heading = panel->CreateChild<Text>();
        heading->SetStyleAuto();
        heading->SetText(title);
        heading->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 30);
        heading->SetTextAlignment(HA_CENTER);
        heading->SetMinSize(386, 46);
        auto* detail = panel->CreateChild<Text>();
        detail->SetStyleAuto();
        detail->SetText(subtitle);
        detail->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 16);
        detail->SetTextAlignment(HA_CENTER);
        detail->SetMinSize(386, 28);
        return panel;
    }

    void AddButton(UIElement* panel, const ea::string& caption,
        void (Rd3Application::*handler)(StringHash, VariantMap&), int width = 386)
    {
        auto* button = panel->CreateChild<Button>();
        button->SetMinSize(width, 42);
        button->SetStyleAuto();
        auto* text = button->CreateChild<Text>();
        text->SetStyleAuto();
        text->SetText(caption);
        text->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 17);
        text->SetAlignment(HA_CENTER, VA_CENTER);
        text->SetTextAlignment(HA_CENTER);
        SubscribeToEvent(button, E_RELEASED, handler);
    }

    void AddCarSelector(Window* panel)
    {
        auto* row = panel->CreateChild<UIElement>();
        row->SetMinSize(386, 42);
        row->SetLayout(LM_HORIZONTAL, 8);
        AddButton(row, "<", URHO3D_HANDLER(Rd3Application, HandlePrevCarPressed), 84);
        carSelectLabel_ = row->CreateChild<Text>();
        carSelectLabel_->SetStyleAuto();
        carSelectLabel_->SetFont(GetSubsystem<ResourceCache>()->GetResource<Font>("Fonts/Anonymous Pro.ttf"), 15);
        carSelectLabel_->SetAlignment(HA_CENTER, VA_CENTER);
        carSelectLabel_->SetTextAlignment(HA_CENTER);
        carSelectLabel_->SetMinSize(202, 42);
        AddButton(row, ">", URHO3D_HANDLER(Rd3Application, HandleNextCarPressed), 84);
        UpdateCarSelectLabel();
    }

    void UpdateCarSelectLabel()
    {
        if (!carSelectLabel_)
            return;
        ea::string text = ea::string("Car  ") + selectedCarId_.c_str() + "  (" +
            ea::to_string(selectedCarIndex_ + 1) + "/" + ea::to_string(availableCars_.size()) + ")";
        carSelectLabel_->SetText(text);
    }

    void CycleCar(int delta)
    {
        if (availableCars_.empty())
            return;
        const int count = static_cast<int>(availableCars_.size());
        int next = (static_cast<int>(selectedCarIndex_) + delta) % count;
        if (next < 0)
            next += count;
        selectedCarIndex_ = static_cast<size_t>(next);
        selectedCarId_ = availableCars_[selectedCarIndex_];
        UpdateCarSelectLabel();
    }

    void SetState(AppState state)
    {
        state_ = state;
        steering_.Reset();
        mainMenu_->SetVisible(state == AppState::MainMenu);
        pauseMenu_->SetVisible(state == AppState::Paused);
        resultsMenu_->SetVisible(state == AppState::Results);
        hudPanel_->SetVisible(state == AppState::Driving || state == AppState::Paused);
    }

    void StartMode(bool race)
    {
        raceMode_ = race;
        if (ResetSession())
            SetState(AppState::Driving);
    }

    void HandleStartPressed(StringHash, VariantMap&) { StartMode(false); }
    void HandleRacePressed(StringHash, VariantMap&) { StartMode(true); }
    void HandlePrevCarPressed(StringHash, VariantMap&) { CycleCar(-1); }
    void HandleNextCarPressed(StringHash, VariantMap&) { CycleCar(1); }
    void HandleContinuePressed(StringHash, VariantMap&) { SetState(AppState::Driving); }
    void HandleMenuPressed(StringHash, VariantMap&) { SetState(AppState::MainMenu); }
    void HandleQuitPressed(StringHash, VariantMap&) { engine_->Exit(); }

    void HandleRestartPressed(StringHash, VariantMap&)
    {
        if (ResetSession())
            SetState(AppState::Driving);
    }

    void HandleUpdate(StringHash, VariantMap& eventData)
    {
        Input* input = GetSubsystem<Input>();
        if (input->GetKeyPress(KEY_ESCAPE))
        {
            if (state_ == AppState::Driving)
                SetState(AppState::Paused);
            else if (state_ == AppState::Paused)
                SetState(AppState::Driving);
            else if (state_ == AppState::Results)
                SetState(AppState::MainMenu);
            else
                engine_->Exit();
            return;
        }
        if (state_ != AppState::Driving)
            return;

        const float dt = eventData[Update::P_TIMESTEP].GetFloat();
        if (input->GetKeyPress(KEY_C))
            cameraMode_ = cameraMode_ == CameraMode::Chase ? CameraMode::Close :
                (cameraMode_ == CameraMode::Close ? CameraMode::Far : CameraMode::Chase);
        if (raceMode_ && racePhase_ == RD3_RACE_RUNNING && input->GetKeyPress(KEY_R))
        {
            if (rd3_race_reset_player(race_.get()) != 0)
            {
                ErrorExit(ea::string("Race recovery failed: ") + rd3_last_error());
                return;
            }
            steering_.Reset();
            ResetCameraRig();
        }
        if (!drivingDevice_)
        {
            unsigned joystick{}, axis{};
            if (rd3::EnvironmentIndex("RD3_STEERING_JOYSTICK", joystick))
            {
                if (std::getenv("RD3_STEERING_AXIS") &&
                    !rd3::EnvironmentIndex("RD3_STEERING_AXIS", axis))
                    std::fprintf(stderr, "Invalid RD3_STEERING_AXIS; using axis 0\n");
                drivingDevice_ = std::make_unique<rd3::AxisDrivingDevice>(
                    *input, joystick, axis, EnvFlag("RD3_STEERING_INVERT"));
            }
            else
            {
                if (std::getenv("RD3_STEERING_JOYSTICK"))
                    std::fprintf(stderr, "Invalid RD3_STEERING_JOYSTICK; using keyboard\n");
                drivingDevice_ = std::make_unique<rd3::KeyboardDrivingDevice>(*input);
            }
        }
        // Do not advance steering during lost focus. An absolute device resumes
        // at its actual position; keyboard Rate restarts from centre.
        if (!input->HasFocus())
            steering_.Reset();
        const rd3::DeviceFrame device = drivingDevice_->Read();
        const float stepDt = std::isfinite(dt) ? std::clamp(dt, 0.0f, 0.25f) : 0.0f;
        Rd3Input controls{};
        controls.throttle = device.throttle;
        controls.brake = device.brake;
        controls.handbrake = device.handbrake;
        // Match the core's accepted frame-time budget; discarded catch-up time
        // must not wind the virtual control on ahead of the simulation.
        // Race countdown/finish does not simulate steering at all.
        const bool steeringActive = !raceMode_ || racePhase_ == RD3_RACE_RUNNING;
        if (!steeringActive)
            steering_.Reset();
        controls.steer = steering_.Advance(device.steering,
            steeringActive ? rd3::SteeringFrameTime(stepDt) : 0.0f);
        controls.shift_up = device.shiftUp ? 1u : 0u;
        controls.shift_down = device.shiftDown ? 1u : 0u;
        // Debug aids: RD3_AUTOPILOT=1 drives the core's autopilot so wheel and
        // camera motion can be verified without keyboard input.
        const uint32_t driveMode = EnvFlag("RD3_AUTOPILOT") ? 1u : 0u;
        if (raceMode_)
        {
            Rd3RaceSnapshot race{};
            if (rd3_race_step(race_.get(), stepDt, driveMode, &controls, &race) != 0)
            {
                ErrorExit(ea::string("rd3_race_step failed: ") + rd3_last_error());
                return;
            }
            ApplyRaceSnapshot(race, dt);
            return;
        }

        Rd3Snapshot state{};
        if (rd3_step(session_.get(), stepDt, driveMode, &controls, &state) != 0)
        {
            ErrorExit(ea::string("rd3_step failed: ") + rd3_last_error());
            return;
        }
        ApplySnapshot(state, dt);
    }

    void ResetCameraRig()
    {
        cameraInitialized_ = false;
        cameraAnchor_ = Vector3::ZERO;
        cameraAzimuth_ = 0.0f;
        smoothedCameraSpeed_ = 0.0f;
        lookBackAngle_ = 0.0f;
        if (camera_)
            camera_->SetFov(cameraFovBase_);
    }

    bool ApplyRaceSnapshot(const Rd3RaceSnapshot& race, float dt)
    {
        // Grid slots stay fixed even when ranks change.
        if (race.player_index != RD3_RACE_CARS - 1 || race.phase > RD3_RACE_FINISHED)
        {
            ErrorExit("Unexpected race grid or phase");
            return false;
        }
        racePhase_ = race.phase;
        for (unsigned i = 0; i < race.player_index; ++i)
            cars_[i].Apply(race.cars[i].state);
        const auto& player = race.cars[race.player_index];
        char line[128];
        if (race.phase == RD3_RACE_COUNTDOWN)
            std::snprintf(line, sizeof(line), "\nCountdown  %.0f   |   P%u/%u",
                std::ceil(race.countdown_s), player.rank, RD3_RACE_CARS);
        else
            std::snprintf(line, sizeof(line), "\n%s  %.1f s   |   P%u/%u",
                race.phase == RD3_RACE_FINISHED ? "Finished" : "Running", race.race_time_s,
                player.rank, RD3_RACE_CARS);

        ea::string standings(line);
        for (unsigned rank = 1; rank <= RD3_RACE_CARS; ++rank)
        {
            for (const auto& car : race.cars)
            {
                if (car.rank != rank)
                    continue;
                std::snprintf(line, sizeof(line), "\n%u  %-4.16s  %-3s  Laps %u/%u  Gap %6.1f m",
                    rank, car.car_id, &car == &player ? "YOU" : "AI", std::min(car.state.completed_laps, race.laps),
                    race.laps, car.gap_m);
                standings += line;
            }
        }
        ApplySnapshot(player.state, dt, standings);
        if (race.phase == RD3_RACE_FINISHED)
        {
            std::snprintf(line, sizeof(line), "Position %u/%u   Time %.2f s\nBest lap %.2f s",
                player.rank, RD3_RACE_CARS, player.finished_at_s, player.best_lap_s);
            resultsText_->SetText(ea::string(line) + "\n" + standings);
            SetState(AppState::Results);
        }
        return true;
    }

    void ApplySnapshot(const Rd3Snapshot& state, float dt, const ea::string& standings = {})
    {
        const Vector3 carPosition(state.position[0], state.position[1], state.position[2]);
        const Quaternion carRotation(state.rotation[3], state.rotation[0], state.rotation[1], state.rotation[2]);
        cars_.back().Apply(state);
        UpdateChaseCamera(carPosition, carRotation, state, dt);
        char text[256];
        const char* gear = state.gear < 0 ? "R" : (state.gear == 0 ? "N" : nullptr);
        const char* cameraMode = cameraMode_ == CameraMode::Chase ? "CHASE" :
            (cameraMode_ == CameraMode::Close ? "CLOSE" : "FAR");
        if (raceMode_)
        {
            const auto gearLabel = gear ? std::string(gear) : std::to_string(state.gear);
            std::snprintf(text, sizeof(text), "%.0f km/h   %.0f rpm   Gear %s   Cam %s",
                state.speed_mps * 3.6f, state.rpm, gearLabel.c_str(), cameraMode);
        }
        else if (gear)
            std::snprintf(text, sizeof(text), "%.0f km/h    %.0f rpm    %s    Laps %u    Cam %s",
                state.speed_mps * 3.6f, state.rpm, gear, state.completed_laps, cameraMode);
        else
            std::snprintf(text, sizeof(text), "%.0f km/h    %.0f rpm    Gear %d    Laps %u    Cam %s",
                state.speed_mps * 3.6f, state.rpm, state.gear, state.completed_laps, cameraMode);
        hud_->SetText(text + standings);
    }

    void UpdateChaseCamera(const Vector3& carPosition, const Quaternion& carRotation,
        const Rd3Snapshot& state, float dt)
    {
        constexpr float pi = 3.14159265358979323846f;
        constexpr float yawDeadZone = 4.0f * pi / 180.0f;
        const float safeDt = std::isfinite(dt) ? std::clamp(dt, 0.0f, 0.1f) : 0.0f;
        const Vector3 forward = (carRotation * Vector3::FORWARD).Normalized();
        const Vector3 planarForward = Vector3(forward.x_, 0.0f, forward.z_).Normalized();
        const float yaw = std::atan2(planarForward.x_, planarForward.z_);

        // The physics COM carries suspension/road vertical bounce directly. If the
        // camera copies it rigidly, the whole world shakes; if the car does too,
        // road vibration cancels out. Keep a filtered anchor for the camera rig
        // and cancel its horizontal lag along the view direction, so the fixed
        // chase distance is preserved while vertical and lateral motion remain
        // readable relative to the frame.
        const Vector3 velocity(state.velocity[0], 0.0f, state.velocity[2]);
        const float rawSpeed = std::min(velocity.Length(), 150.0f);
        smoothedCameraSpeed_ += (rawSpeed - smoothedCameraSpeed_) * ExpSmoothing(6.0f, safeDt);
        const float speedNorm = std::clamp(smoothedCameraSpeed_ / 60.0f, 0.0f, 1.0f);
        const bool moving = rawSpeed > 0.5f;
        const bool reversing = velocity.DotProduct(planarForward) < 0.0f;
        const float heading = moving ? std::atan2(velocity.x_, velocity.z_) : yaw;
        const float blend = moving && !reversing ? std::clamp((smoothedCameraSpeed_ - 1.5f) / 6.0f, 0.0f, 1.0f) : 0.0f;
        const float targetAzimuth = yaw + AngleDelta(yaw, heading) * blend;

        if (!cameraInitialized_)
        {
            cameraAzimuth_ = yaw;
            cameraAnchor_ = carPosition;
        }
        else
        {
            if ((carPosition - cameraAnchor_).Length() > 15.0f)
                cameraAnchor_ = carPosition;
            cameraAnchor_.x_ += (carPosition.x_ - cameraAnchor_.x_) * ExpSmoothing(16.0f, safeDt);
            cameraAnchor_.y_ += (carPosition.y_ - cameraAnchor_.y_) * ExpSmoothing(3.0f, safeDt);
            cameraAnchor_.z_ += (carPosition.z_ - cameraAnchor_.z_) * ExpSmoothing(16.0f, safeDt);

            // Hold azimuth inside a soft dead zone; only pull back toward the
            // travel heading once the rig is clearly off-axis. A hard latch/snap
            // would introduce a sawtooth recenter pulse.
            const float yawError = AngleDelta(cameraAzimuth_, targetAzimuth);
            if (std::abs(yawError) > yawDeadZone)
            {
                const float excess = yawError - std::copysign(yawDeadZone, yawError);
                const float recenterRate = 5.0f + 3.0f * speedNorm;
                cameraAzimuth_ += excess * ExpSmoothing(recenterRate, safeDt);
            }
        }

        float back = 6.0f;
        float up = 2.2f;
        if (cameraMode_ == CameraMode::Close)
        {
            back = 4.0f;
            up = 1.3f;
        }
        else if (cameraMode_ == CameraMode::Far)
        {
            back = 10.0f;
            up = 3.0f;
        }
        const bool lookBack = GetSubsystem<Input>()->GetKeyDown(KEY_B);
        const float targetLookBack = lookBack ? pi : 0.0f;
        lookBackAngle_ += std::clamp(targetLookBack - lookBackAngle_, -3.0f * safeDt, 3.0f * safeDt);
        const float azimuth = cameraAzimuth_ + lookBackAngle_;
        const Vector3 viewForward(std::sin(azimuth), 0.0f, std::cos(azimuth));

        // Re-anchor the rig's longitudinal position to the car along the view
        // direction. This cancels horizontal filter lag (which would otherwise
        // change the apparent chase distance with speed) without feeding the
        // raw vertical bounce back into camera pitch.
        const Vector3 anchorToCar = carPosition - cameraAnchor_;
        const Vector3 viewBase = cameraAnchor_ + viewForward * anchorToCar.DotProduct(viewForward);
        up += 0.12f * speedNorm;
        const Vector3 desiredPosition = viewBase + Vector3::UP * up - viewForward * back;
        // A small fixed lead keeps the car just below screen centre in every
        // camera preset. The old world-space 10/s look smoothing effectively
        // cancelled its speed-dependent look ahead at speed (and made aim pump
        // on acceleration), so speed feel now comes from FOV alone.
        const Vector3 targetLook = viewBase + viewForward * 0.5f;
        cameraNode_->SetPosition(desiredPosition);
        cameraNode_->LookAt(targetLook);
        camera_->SetFov(cameraFovBase_ + 5.729578f * speedNorm);
        cameraInitialized_ = true;
    }

    bool ValidateAssetPair(const std::string& simulationSpec,
        const std::filesystem::path& renderRoot, const ea::string& trackKey, const ea::string& carId)
    {
        if (IsPackSpec(simulationSpec))
        {
            const int32_t contained = rd3_pack_has(simulationSpec.c_str(),
                trackKey.c_str(), carId.c_str());
            if (contained < 0)
                return AssetErrorExit(ea::string("Could not inspect simulation asset pack: ") + rd3_last_error());
            if (contained != 1)
                return AssetErrorExit(ea::string("Asset pack does not declare the selected track or car: ") +
                    trackKey + " / " + carId);
            return true;
        }
        const std::filesystem::path simulationRoot(simulationSpec);
        JSONValue simulationCatalog;
        JSONValue renderCatalog;
        if (!ReadJson(simulationRoot / "manifest.json", simulationCatalog) ||
            !ReadJson(renderRoot / "manifest.json", renderCatalog))
            return false;

        auto findTrackManifest = [&](const JSONValue& catalog, ea::string& manifestRel)
        {
            if (!catalog.Get("tracks").IsArray())
                return false;
            for (const JSONValue& track : catalog.Get("tracks").GetArray())
            {
                if (!track.IsObject())
                    continue;
                if (track.Get("trackKey").GetString() == trackKey && track.Get("manifest").IsString())
                {
                    manifestRel = track.Get("manifest").GetString();
                    return true;
                }
            }
            return false;
        };
        auto findCarModel = [&](const JSONValue& catalog, ea::string& modelRel)
        {
            if (!catalog.Get("cars").IsArray())
                return false;
            for (const JSONValue& car : catalog.Get("cars").GetArray())
            {
                if (!car.IsObject())
                    continue;
                if (car.Get("carId").GetString() == carId && car.Get("glbs").IsArray() &&
                    !car.Get("glbs").GetArray().empty() && car.Get("glbs").GetArray().front().Get("path").IsString())
                {
                    modelRel = car.Get("glbs").GetArray().front().Get("path").GetString();
                    return true;
                }
            }
            return false;
        };

        ea::string simulationTrackManifest;
        ea::string renderTrackManifest;
        ea::string simulationCarModel;
        ea::string renderCarModel;
        if (!findTrackManifest(simulationCatalog, simulationTrackManifest) ||
            !findTrackManifest(renderCatalog, renderTrackManifest) ||
            !findCarModel(simulationCatalog, simulationCarModel) ||
            !findCarModel(renderCatalog, renderCarModel))
            return AssetErrorExit("Simulation/render catalogs do not both contain the selected track and car");
        if (simulationTrackManifest != renderTrackManifest || simulationCarModel != renderCarModel)
            return AssetErrorExit("Baked and decompiled manifests select different track/car resources");
        if (!IsSafeRelativePath(simulationTrackManifest) || !IsSafeRelativePath(simulationCarModel))
            return AssetErrorExit("Unsafe track or car path in paired asset manifests");
        {
            std::error_code existsEc;
            if (!std::filesystem::exists(simulationRoot / simulationTrackManifest.c_str(), existsEc) ||
                !std::filesystem::exists(renderRoot / renderTrackManifest.c_str(), existsEc) ||
                !std::filesystem::exists(simulationRoot / simulationCarModel.c_str(), existsEc) ||
                !std::filesystem::exists(renderRoot / renderCarModel.c_str(), existsEc))
                return AssetErrorExit("Paired manifests reference missing track or car resources");
        }
        if (!IsPathWithinRoot(simulationRoot, simulationRoot / simulationTrackManifest.c_str()) ||
            !IsPathWithinRoot(renderRoot, renderRoot / renderTrackManifest.c_str()) ||
            !IsPathWithinRoot(simulationRoot, simulationRoot / simulationCarModel.c_str()) ||
            !IsPathWithinRoot(renderRoot, renderRoot / renderCarModel.c_str()))
            return AssetErrorExit("Track or car resource escapes the asset root");

        JSONValue simulationTrack;
        JSONValue renderTrack;
        if (!ReadJson(simulationRoot / simulationTrackManifest.c_str(), simulationTrack) ||
            !ReadJson(renderRoot / renderTrackManifest.c_str(), renderTrack))
            return false;
        const auto& simulationChunks = simulationTrack.Get("chunks").GetArray();
        const auto& renderChunks = renderTrack.Get("chunks").GetArray();
        if (simulationChunks.size() != renderChunks.size())
            return AssetErrorExit("Baked and decompiled track manifests have different chunk counts");
        for (unsigned i = 0; i < simulationChunks.size(); ++i)
        {
            if (simulationChunks[i].Get("path").GetString() != renderChunks[i].Get("path").GetString() ||
                simulationChunks[i].Get("alwaysLoaded").GetBool() != renderChunks[i].Get("alwaysLoaded").GetBool())
                return AssetErrorExit("Baked and decompiled track manifests disagree on chunk layout");
        }
        return true;
    }

    bool ResolveTrackChunks(const std::filesystem::path& renderRoot, const ea::string& trackKey,
        std::vector<std::filesystem::path>& result)
    {
        JSONValue root;
        if (!ReadJson(renderRoot / "manifest.json", root))
            return false;
        for (const JSONValue& track : root.Get("tracks").GetArray())
        {
            if (track.Get("trackKey").GetString() != trackKey)
                continue;
            const ea::string manifestRel = track.Get("manifest").GetString();
            if (!IsSafeRelativePath(manifestRel))
                return AssetErrorExit("Unsafe track manifest path in root manifest: " + manifestRel);
            const auto manifestPath = renderRoot / manifestRel.c_str();
            if (!IsPathWithinRoot(renderRoot, manifestPath))
                return AssetErrorExit("Track manifest escapes render asset root");
            JSONValue manifest;
            if (!ReadJson(manifestPath, manifest))
                return false;
            const auto trackDir = std::filesystem::path(manifestRel.c_str()).parent_path();
            for (const JSONValue& chunk : manifest.Get("chunks").GetArray())
            {
                const ea::string chunkRel = chunk.Get("path").GetString();
                if (!IsSafeRelativePath(chunkRel))
                    return AssetErrorExit("Unsafe chunk path in track manifest: " + chunkRel);
                const auto path = renderRoot / trackDir / chunkRel.c_str();
                {
                    std::error_code existsEc;
                    if (!std::filesystem::exists(path, existsEc))
                        return AssetErrorExit(ea::string("Manifest chunk is missing: ") + path.string().c_str());
                }
                if (!IsPathWithinRoot(renderRoot, path))
                    return AssetErrorExit("Manifest chunk escapes render asset root");
                if (!std::filesystem::is_regular_file(path))
                    return AssetErrorExit(ea::string("Manifest chunk is not a regular file: ") + path.string().c_str());
                if (path.extension() == ".glb")
                    result.push_back(path);
            }
            if (result.empty())
                return AssetErrorExit("Track manifest has no GLB chunks: " + trackKey);
            URHO3D_LOGINFO("Resolved {} track chunks from {}", result.size(), manifestPath.string().c_str());
            return true;
        }
        return AssetErrorExit("Track key is not present in root manifest: " + trackKey);
    }

    bool ResolveCarModel(const std::filesystem::path& renderRoot, const ea::string& carId,
        std::filesystem::path& result, bool& fromPack)
    {
        fromPack = false;
        if (IsPackSpec(assetRoot_))
        {
            std::vector<char> modelBuffer(8192);
            const int32_t resolved = rd3_pack_car_model(assetRoot_.c_str(), carId.c_str(),
                modelBuffer.data(), modelBuffer.size());
            if (resolved < 0)
                return AssetErrorExit(ea::string("Could not resolve pack car model: ") + rd3_last_error());
            if (resolved == 1)
            {
                result = std::filesystem::path(modelBuffer.data());
                std::error_code existsEc;
                if (!std::filesystem::is_regular_file(result, existsEc))
                    return AssetErrorExit(ea::string("Pack car model is missing or not a file: ") +
                        result.string().c_str());
                fromPack = true;
                URHO3D_LOGINFO("Resolved car {} model {} from simulation asset pack",
                    carId.c_str(), result.string().c_str());
                return true;
            }
        }
        JSONValue root;
        if (!ReadJson(renderRoot / "manifest.json", root))
            return false;
        for (const JSONValue& car : root.Get("cars").GetArray())
        {
            if (car.Get("carId").GetString() != carId)
                continue;
            const auto& glbs = car.Get("glbs").GetArray();
            if (glbs.empty())
                return AssetErrorExit("Car has no GLB entries in root manifest: " + carId);
            // Match the original app: the first GLB in the manifest is the visual model.
            const ea::string modelRel = glbs.front().Get("path").GetString();
            if (!IsSafeRelativePath(modelRel))
                return AssetErrorExit("Unsafe car GLB path in root manifest: " + modelRel);
            result = renderRoot / modelRel.c_str();
            {
                std::error_code existsEc;
                if (!std::filesystem::exists(result, existsEc))
                    return AssetErrorExit(ea::string("Manifest car GLB is missing: ") + result.string().c_str());
            }
            if (!IsPathWithinRoot(renderRoot, result))
                return AssetErrorExit("Manifest car GLB escapes render asset root");
            if (!std::filesystem::is_regular_file(result))
                return AssetErrorExit(ea::string("Manifest car GLB is not a regular file: ") + result.string().c_str());
            URHO3D_LOGINFO("Resolved car {} model {} from root manifest", carId, modelRel.c_str());
            return true;
        }
        return AssetErrorExit("Car ID is not present in root manifest: " + carId);
    }

    bool ReadJson(const std::filesystem::path& path, JSONValue& result)
    {
        std::ifstream input(path, std::ios::binary);
        if (!input)
            return AssetErrorExit(ea::string("Could not open asset manifest: ") + path.string().c_str());
        const std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
        if (!JSONFile::ParseJSON(text.c_str(), result))
            return AssetErrorExit(ea::string("Could not parse asset manifest: ") + path.string().c_str());
        return true;
    }

    // Ported from the original track_materials.rs name family: large ground
    // overlays (dirt*/cam_fls*) sit under the road and are dropped by default;
    // RD3_GROUND_OVERLAYS=1 restores the original --ground-overlays behavior.
    static bool IsGroundOverlayMaterial(const ea::string& materialName)
    {
        if (EnvFlag("RD3_GROUND_OVERLAYS"))
            return false;
        ea::string stem = materialName;
        // Imported material names look like "Materials/dirt_01_d.xml".
        const size_t slash = stem.rfind('/');
        if (slash != ea::string::npos)
            stem = stem.substr(slash + 1);
        const size_t dot = stem.rfind('.');
        if (dot != ea::string::npos)
            stem = stem.substr(0, dot);
        for (char& c : stem)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return stem.rfind("dirt", 0) == 0 || stem.rfind("cam_fls", 0) == 0;
    }

    static void ApplyTreeAlphaMask(Material* material)
    {
        // don1/rai exports both individual trees and the distant tree lines
        // as OPAQUE despite their albedo alpha. Exclude sha_tree* decals.
        const ea::string name = GetFileName(material->GetName()).to_lower();
        if (name.rfind("tree_", 0) != 0 && name.rfind("tsh_", 0) != 0)
            return;
        if (material->GetPixelShaderDefines().contains("ALPHAMASK"))
            return;

        // Mirror the glTF importer's MASK path, retaining PBR and depth writes.
        material->SetVertexShaderDefines("ALPHAMASK " + material->GetVertexShaderDefines());
        material->SetPixelShaderDefines("ALPHAMASK " + material->GetPixelShaderDefines());
        material->SetShaderParameter("AlphaCutoff", 0.5f);
    }

    bool PrepareTrackModel(Node* node, StaticModel* source, const ea::string& chunkName)
    {
        Model* model = source->GetModel();
        if (!model)
            return true;
        ea::vector<unsigned> kept;
        for (unsigned i = 0; i < model->GetNumGeometries(); ++i)
        {
            Material* material = source->GetMaterial(i);
            if (material && IsGroundOverlayMaterial(material->GetName()))
                continue;
            if (material)
                ApplyTreeAlphaMask(material);
            kept.push_back(i);
        }
        if (kept.size() == model->GetNumGeometries())
            return true;
        if (kept.empty())
        {
            node->RemoveComponent(source);
            URHO3D_LOGINFO("Dropped ground-overlay chunk {}", chunkName);
            return true;
        }
        auto replacement = MakeShared<Model>(context_);
        replacement->SetName(ea::string(chunkName) + "Stripped");
        replacement->SetBoundingBox(model->GetBoundingBox());
        ea::vector<unsigned> morphStarts;
        ea::vector<unsigned> morphCounts;
        for (unsigned i = 0; i < model->GetVertexBuffers().size(); ++i)
        {
            morphStarts.push_back(model->GetMorphRangeStart(i));
            morphCounts.push_back(model->GetMorphRangeCount(i));
        }
        if (!replacement->SetVertexBuffers(model->GetVertexBuffers(), morphStarts, morphCounts) ||
            !replacement->SetIndexBuffers(model->GetIndexBuffers()))
            return AssetErrorExit(ea::string("Could not rebuild stripped model for chunk ") + chunkName);
        replacement->SetNumGeometries(kept.size());
        for (unsigned out = 0; out < kept.size(); ++out)
        {
            const unsigned lodCount = model->GetNumGeometryLodLevels(kept[out]);
            if (lodCount == 0 || !replacement->SetNumGeometryLodLevels(out, lodCount))
                return AssetErrorExit(ea::string("Could not rebuild stripped model LODs for chunk ") + chunkName);
            for (unsigned lod = 0; lod < lodCount; ++lod)
            {
                if (!replacement->SetGeometry(out, lod, model->GetGeometry(kept[out], lod)))
                    return AssetErrorExit(ea::string("Could not rebuild stripped model geometry for chunk ") + chunkName);
            }
            replacement->SetGeometryCenter(out, model->GetGeometryCenter(kept[out]));
            if (Material* material = source->GetMaterial(kept[out]))
                source->SetMaterial(out, material);
        }
        source->SetModel(replacement);
        primitiveModels_.push_back(replacement);
        URHO3D_LOGINFO("Stripped {} ground-overlay geometries from {}",
            model->GetNumGeometries() - kept.size(), chunkName);
        return true;
    }

    static bool IsSafeRelativePath(const ea::string& path)
    {
        if (path.empty() || std::filesystem::path(path.c_str()).is_absolute())
            return false;
        for (const auto& component : std::filesystem::path(path.c_str()))
            if (component == "..")
                return false;
        return true;
    }

    static bool IsPathWithinRoot(const std::filesystem::path& root,
        const std::filesystem::path& path)
    {
        std::error_code ec;
        const auto canonicalRoot = std::filesystem::canonical(root, ec);
        if (ec)
            return false;
        const auto canonicalPath = std::filesystem::canonical(path, ec);
        if (ec)
            return false;
        const auto relative = canonicalPath.lexically_relative(canonicalRoot);
        if (relative.empty() || relative.is_absolute())
            return false;
        return *relative.begin() != "..";
    }

    bool AssetErrorExit(const ea::string& message)
    {
        URHO3D_LOGERROR("{}", message);
        ErrorExit(message);
        return false;
    }

    bool ConfigureSky(StaticModel* source)
    {
        auto* cache = GetSubsystem<ResourceCache>();
        auto* dome = cache->GetResource<Technique>("Techniques/DiffSkymesh.xml");
        auto* terrain = cache->GetResource<Technique>("Techniques/UnlitOpaque.xml");
        if (!dome || !terrain || !source->GetModel())
            return AssetErrorExit("Missing sky model or sky techniques");

        // DiffSkymesh uses the original UVs but replaces translation with the
        // camera position and writes far-plane depth. The horizon is actual
        // terrain in the same GLB: keep its world transform, fog and alpha test.
        source->SetOccludee(false);
        for (unsigned i = 0; i < source->GetModel()->GetNumGeometries(); ++i)
        {
            Material* original = source->GetMaterial(i);
            if (!original)
                return AssetErrorExit("Missing sky material");
            const ea::string name = GetFileName(original->GetName()).to_lower();
            const bool horizon = name.contains("hor");
            auto material = original->Clone();
            material->SetNumTechniques(1);
            material->SetTechnique(0, horizon ? terrain : dome);
            const bool masked = horizon && original->GetPixelShaderDefines().contains("ALPHAMASK");
            material->SetVertexShaderDefines(masked ? "ALPHAMASK" : "");
            material->SetPixelShaderDefines(masked ? "ALPHAMASK" : "");
            material->SetCullMode(CULL_NONE);
            if (!horizon)
                material->SetShaderParameter("MatDiffColor", Color(0.95f, 0.98f, 1.0f));
            source->SetMaterial(i, material);
            URHO3D_LOGINFO("Sky material {}: {}", name, horizon ? "world horizon" : "camera dome");
        }
        return true;
    }

    bool ImportTrackChunks(const std::filesystem::path& renderRoot,
        const std::vector<std::filesystem::path>& chunkPaths)
    {
        auto* cache = GetSubsystem<ResourceCache>();
        unsigned imported = 0;
        for (const auto& chunkPath : chunkPaths)
        {
            std::error_code relativeEc;
            const std::string relative = std::filesystem::relative(chunkPath, renderRoot, relativeEc).generic_string();
            if (relativeEc || relative.empty())
                return AssetErrorExit(ea::string("Could not relativize manifest chunk: ") + chunkPath.string().c_str());
            std::string assetName = relative;
            std::replace(assetName.begin(), assetName.end(), '/', '_');
            GLTFImporterSettings settings;
            settings.assetName_ = assetName.c_str();
            settings.mirrorX_ = true;
            settings.gpuResources_ = true;
            auto importer = MakeShared<GLTFImporter>(context_, settings);
            if (!importer->LoadFile(chunkPath.string().c_str()))
                return AssetErrorExit(ea::string("Could not load manifest chunk: ") + chunkPath.string().c_str());
            const ea::string prefix = ea::string("Track/") + assetName.c_str() + "/";
            if (!importer->Process("", prefix, nullptr))
                return AssetErrorExit(ea::string("Could not process manifest chunk: ") + chunkPath.string().c_str());
            const ea::string prefabName = prefix + "Prefab.prefab";
            auto* prefab = cache->GetResource<PrefabResource>(prefabName);
            if (!prefab)
                return AssetErrorExit(ea::string("Importer produced no prefab for manifest chunk: ") + chunkPath.string().c_str());
            Node* chunkRoot = prefab->InstantiateReference(scene_);
            {
                ea::vector<Node*> chunkModels;
                chunkRoot->GetChildrenWithComponent<StaticModel>(chunkModels, true);
                if (StaticModel* rootModel = chunkRoot->GetComponent<StaticModel>())
                    chunkModels.push_back(chunkRoot);
                for (Node* node : chunkModels)
                {
                    auto* model = node->GetComponent<StaticModel>();
                    // Keep the single shadow pass limited to the moving car.
                    model->SetCastShadows(false);
                    if (chunkPath.filename() == "sky.glb")
                    {
                        if (!ConfigureSky(model))
                            return false;
                    }
                    else if (!PrepareTrackModel(node, model, assetName.c_str()))
                        return false;
                }
            }
            importers_.push_back(importer);
            ++imported;
        }
        if (imported != chunkPaths.size())
            return AssetErrorExit("Not all manifest-declared track chunks were imported");
        URHO3D_LOGINFO("Imported {} manifest-declared track chunks", imported);
        return true;
    }

    bool LoadCarPartTransforms(const std::filesystem::path& renderRoot,
        const std::filesystem::path& carFile, unsigned primitiveCount,
        std::vector<Matrix3x4>& transforms)
    {
        const auto partsPath = renderRoot / "cars/parts.json";
        JSONValue parts;
        if (!ReadJson(partsPath, parts))
        {
            // Original behavior (parts.rs PartTransforms::load): a missing or
            // invalid parts table degrades to identity transforms instead of
            // aborting startup.
            URHO3D_LOGWARNING("cars/parts.json unavailable ({}); car parts will use identity transforms",
                partsPath.string().c_str());
            transforms.assign(primitiveCount, Matrix3x4());
            return true;
        }
        std::error_code keyEc;
        std::string key = std::filesystem::relative(carFile, renderRoot, keyEc).generic_string();
        if (keyEc || key.empty())
            return AssetErrorExit(ea::string("Could not relativize car model path: ") + carFile.string().c_str());
        if (key.rfind("cars/", 0) == 0)
            key.erase(0, 5);
        if (key.size() >= 4 && key.substr(key.size() - 4) == ".glb")
            key.resize(key.size() - 4);
        std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        const JSONValue& entry = parts.Get(key.c_str());
        if (!entry.IsObject())
        {
            URHO3D_LOGWARNING("No cars/parts.json entry for {}; car parts will use identity transforms", key.c_str());
            transforms.assign(primitiveCount, Matrix3x4());
            return true;
        }
        const auto& frameRows = entry.Get("f").GetArray();
        const auto& primitiveFrames = entry.Get("p").GetArray();
        if (primitiveFrames.size() < primitiveCount)
        {
            URHO3D_LOGWARNING("cars/parts.json primitive map is shorter than the imported GLB; identity transforms used");
            transforms.assign(primitiveCount, Matrix3x4());
            return true;
        }
        transforms.assign(primitiveCount, Matrix3x4());
        for (unsigned primitive = 0; primitive < primitiveCount; ++primitive)
        {
            const int frameIndex = primitiveFrames[primitive].GetInt(-1);
            if (frameIndex == -1)
                continue;
            if (frameIndex < 0 || static_cast<unsigned>(frameIndex) >= frameRows.size())
                return AssetErrorExit("cars/parts.json contains an out-of-range frame index");
            const auto& row = frameRows[frameIndex].GetArray();
            if (row.size() != 12)
                return AssetErrorExit("cars/parts.json frame must contain 12 matrix values");
            float m[12];
            for (unsigned i = 0; i < 12; ++i)
            {
                if (!row[i].IsNumber() || !std::isfinite(row[i].GetFloat()))
                    return AssetErrorExit("cars/parts.json contains a non-finite matrix value");
                m[i] = row[i].GetFloat();
            }
            // Match the original row-vector matrix conversion: basis rows become
            // column-vector columns and translation stays in the fourth column.
            // No mirroring here: the rbfx GLTFImporter imports these GLB assets
            // without any geometry mirror (no negative-scale nodes), verified by
            // an independent reviewer against all 97 car GLBs.
            transforms[primitive] = Matrix3x4(
                m[0], m[3], m[6], m[9],
                m[1], m[4], m[7], m[10],
                m[2], m[5], m[8], m[11]);
        }
        URHO3D_LOGINFO("Loaded {} primitive part transforms from {}", primitiveCount, partsPath.string().c_str());
        return true;
    }

    SharedPtr<Model> CreatePrimitiveModel(Model* source, unsigned primitive, const ea::string& name)
    {
        if (!source || primitive >= source->GetNumGeometries())
            return {};
        auto model = MakeShared<Model>(context_);
        model->SetName(name);
        model->SetBoundingBox(source->GetBoundingBox());
        ea::vector<unsigned> morphStarts;
        ea::vector<unsigned> morphCounts;
        for (unsigned i = 0; i < source->GetVertexBuffers().size(); ++i)
        {
            morphStarts.push_back(source->GetMorphRangeStart(i));
            morphCounts.push_back(source->GetMorphRangeCount(i));
        }
        if (!model->SetVertexBuffers(source->GetVertexBuffers(), morphStarts, morphCounts) ||
            !model->SetIndexBuffers(source->GetIndexBuffers()))
            return {};
        model->SetSkeleton(source->GetSkeleton());
        model->SetNumGeometries(1);
        const unsigned lodCount = source->GetNumGeometryLodLevels(primitive);
        if (lodCount == 0 || !model->SetNumGeometryLodLevels(0, lodCount))
            return {};
        for (unsigned lod = 0; lod < lodCount; ++lod)
            if (!model->SetGeometry(0, lod, source->GetGeometry(primitive, lod)))
                return {};
        model->SetGeometryCenter(0, source->GetGeometryCenter(primitive));
        return model;
    }

    bool AddCarPrimitive(Node* parent, StaticModel* source, unsigned primitive,
        const Matrix3x4& transform, const ea::string& name)
    {
        auto primitiveModel = CreatePrimitiveModel(source->GetModel(), primitive, name);
        if (!primitiveModel)
            return AssetErrorExit(ea::string("Could not split imported car primitive ") + name);
        Node* node = parent->CreateChild(name);
        node->SetTransformMatrix(transform);
        auto* visual = node->CreateComponent<StaticModel>();
        visual->SetModel(primitiveModel);
        visual->SetCastShadows(true);
        if (Material* material = source->GetMaterial(primitive))
        {
            // The exporter defaults even painted panels to roughness 0.85.
            // Match only the car paint effects, not tires, windows or decals.
            const ea::string effect = GetFileName(material->GetName()).to_lower();
            const bool metallic = effect.contains("metalicpaint") || effect.contains("metallicpaint");
            if (metallic || effect.contains("glosspaint"))
            {
                auto paint = material->Clone();
                paint->SetShaderParameter("Metallic", metallic ? 0.60f : 0.0f);
                paint->SetShaderParameter("Roughness", metallic ? 0.26f : 0.42f);
                visual->SetMaterial(0, paint);
            }
            else
                visual->SetMaterial(0, material);
        }
        primitiveModels_.push_back(primitiveModel);
        return true;
    }

    bool SplitCarVisual(CarVisual& car, const Rd3CarModelLayout& layout, Node* sourceNode, StaticModel* source,
        const std::vector<Matrix3x4>& transforms, const ea::string& carId)
    {
        Model* model = source->GetModel();
        const unsigned primitiveCount = model ? model->GetNumGeometries() : 0;
        // ABI hardening: the struct is size-checked at startup, but also guard
        // against a corrupt/older library returning out-of-capacity counts or
        // non-monotonic wheel offsets before using them as array indexes.
        if (!model || primitiveCount < layout.body_count + layout.wheel_count ||
            transforms.size() != primitiveCount ||
            layout.body_count > RD3_CAR_MODEL_MAX_PRIMITIVES ||
            layout.wheel_count > RD3_CAR_MODEL_MAX_PRIMITIVES)
            return AssetErrorExit("Car primitive metadata does not match the imported mesh");
        for (unsigned group = 0; group < 4; ++group)
        {
            if (layout.wheel_offsets[group] > layout.wheel_offsets[group + 1] ||
                layout.wheel_offsets[group + 1] > layout.wheel_count)
                return AssetErrorExit("Car layout wheel offsets are not monotonic");
        }
        std::vector<bool> seen(primitiveCount, false);
        auto validatePrimitive = [&](uint32_t primitive)
        {
            if (primitive >= primitiveCount || seen[primitive])
                return false;
            seen[primitive] = true;
            return true;
        };
        for (unsigned i = 0; i < layout.body_count; ++i)
            if (!validatePrimitive(layout.body_primitives[i]))
                return AssetErrorExit("Invalid/duplicate body primitive in car split");
        for (unsigned i = 0; i < layout.wheel_count; ++i)
            if (!validatePrimitive(layout.wheel_primitives[i]))
                return AssetErrorExit("Invalid/duplicate wheel primitive in car split");
        // The core deliberately excludes detached WheelBlur faces (e.g. C5R)
        // and stray wheel-material segments without tread (e.g. hnsx). Do not
        // require those faces to be animated or rendered, but reject any other
        // uncovered geometry rather than silently mispartitioning a car.
        for (unsigned i = 0; i < primitiveCount; ++i)
        {
            if (!seen[i])
            {
                Material* material = source->GetMaterial(i);
                const ea::string name = material ? material->GetName().to_lower() : ea::string();
                const bool detachedWheel = name.contains("wheelblur") || name.contains("_wh0") ||
                    name.contains("tread") || name.contains("wheel");
                if (!detachedWheel)
                    return AssetErrorExit("Car split leaves non-wheel geometry uncovered");
            }
        }

        for (unsigned i = 0; i < layout.body_count; ++i)
        {
            const unsigned primitive = layout.body_primitives[i];
            const ea::string name = ea::string("BodyPrimitive") + ea::to_string(primitive);
            if (!AddCarPrimitive(sourceNode, source, primitive, transforms[primitive], name))
                return false;
        }
        std::array<bool, 4> wheelSlotUsed{};
        bool usedPartsFrames = true;
        for (unsigned group = 0; group < 4; ++group)
        {
            const unsigned begin = layout.wheel_offsets[group];
            const unsigned end = layout.wheel_offsets[group + 1];
            if (begin >= end || end > layout.wheel_count)
                return AssetErrorExit("Original car split has an empty or invalid wheel group");
            const unsigned firstPrimitive = layout.wheel_primitives[begin];
            const Vector3 center = transforms[firstPrimitive].Translation();
            bool usable = std::isfinite(center.x_) && std::isfinite(center.y_) &&
                std::isfinite(center.z_) && std::abs(center.x_) >= 1e-4f && std::abs(center.z_) >= 1e-4f;
            unsigned slot = 0;
            if (usable)
                slot = (center.z_ > 0.0f ? 0u : 2u) + (center.x_ < 0.0f ? 0u : 1u);
            else
            {
                // Original fallback (main.rs car_wheel_rig): when the p3d frame
                // cannot identify a slot, use the core's wheel-arch-derived
                // centers in the core's own FL,FR,RL,RR slot order.
                if (group == 0)
                    usedPartsFrames = false;
                const float* fb = &layout.fallback_wheel_centers[group * 3];
                if (!std::isfinite(fb[0]) || !std::isfinite(fb[1]) || !std::isfinite(fb[2]) ||
                    (fb[0] == 0.0f && fb[2] == 0.0f))
                {
                    static const float defaultCenters[4][3] = {
                        {-0.8f, 0.33f, 1.2f}, {0.8f, 0.33f, 1.2f},
                        {-0.8f, 0.33f, -1.2f}, {0.8f, 0.33f, -1.2f}};
                    slot = group;
                    Node* wheel = sourceNode->CreateChild(ea::string("Wheel") + ea::to_string(slot));
                    wheel->SetPosition(Vector3(defaultCenters[slot][0], defaultCenters[slot][1], defaultCenters[slot][2]));
                    car.wheels[slot] = wheel;
                    car.centers[slot] = wheel->GetPosition();
                    wheelSlotUsed[slot] = true;
                    for (unsigned i = begin; i < end; ++i)
                    {
                        const unsigned primitive = layout.wheel_primitives[i];
                        const ea::string name = ea::string("WheelPrimitive") + ea::to_string(primitive);
                        if (!AddCarPrimitive(wheel, source, primitive, Matrix3x4(), name))
                            return false;
                    }
                    continue;
                }
                slot = (fb[2] > 0.0f ? 0u : 2u) + (fb[0] < 0.0f ? 0u : 1u);
                if (wheelSlotUsed[slot])
                {
                    // Arch derivation ambiguous; trust the core slot order.
                    slot = group;
                }
                Node* wheel = sourceNode->CreateChild(ea::string("Wheel") + ea::to_string(slot));
                wheel->SetPosition(Vector3(fb[0], fb[1], fb[2]));
                car.wheels[slot] = wheel;
                car.centers[slot] = wheel->GetPosition();
                wheelSlotUsed[slot] = true;
                for (unsigned i = begin; i < end; ++i)
                {
                    const unsigned primitive = layout.wheel_primitives[i];
                    const ea::string name = ea::string("WheelPrimitive") + ea::to_string(primitive);
                    if (!AddCarPrimitive(wheel, source, primitive, Matrix3x4(), name))
                        return false;
                }
                continue;
            }
            if (wheelSlotUsed[slot])
                return AssetErrorExit("Duplicate wheel slot in cars/parts.json mapping");
            wheelSlotUsed[slot] = true;
            Node* wheel = sourceNode->CreateChild(ea::string("Wheel") + ea::to_string(slot));
            wheel->SetPosition(center);
            car.wheels[slot] = wheel;
            car.centers[slot] = center;
            for (unsigned i = begin; i < end; ++i)
            {
                const unsigned primitive = layout.wheel_primitives[i];
                const ea::string name = ea::string("WheelPrimitive") + ea::to_string(primitive);
                if (!AddCarPrimitive(wheel, source, primitive, Matrix3x4(), name))
                    return false;
            }
        }
        if (std::find(wheelSlotUsed.begin(), wheelSlotUsed.end(), false) != wheelSlotUsed.end())
            return AssetErrorExit("cars/parts.json does not map all four wheel slots");
        if (!usedPartsFrames)
            URHO3D_LOGWARNING("Car {} wheel centers fell back to wheel-arch/default data", carId.c_str());
        float bodyDropSum = 0.0f;
        for (unsigned i = 0; i < 4; ++i)
        {
            const float hubLocalY = layout.wheel_mount_y[i] - layout.suspension_rest_length[i];
            bodyDropSum += car.centers[i].y_ - hubLocalY;
        }
        const float measuredBodyDrop = bodyDropSum * 0.25f;
        car.bodyDrop = std::isfinite(measuredBodyDrop) ? measuredBodyDrop : layout.body_drop_guess;
        sourceNode->RemoveComponent(source);
        URHO3D_LOGINFO("Split car {} into {} body primitives and four animated wheel groups",
            carId.c_str(), layout.body_count);
        return true;
    }

    static Node* InstantiateCarPrefab(PrefabResource* prefab, Node* parent)
    {
        // ResetSession toggles the whole subtree. A live PrefabReference would
        // destroy and re-create its children, invalidating CarVisual::wheels
        // and undoing the legacy mesh split. Keep the imported nodes instead.
        Node* instance = prefab->InstantiateReference(parent);
        instance->GetComponent<PrefabReference>()->InlineConservative();
        return instance;
    }

    static Node* FindNodeByName(Node* node, const ea::string& name)
    {
        if (!node)
            return nullptr;
        if (node->GetName() == name)
            return node;
        for (unsigned i = 0; i < node->GetNumChildren(); ++i)
        {
            if (Node* found = FindNodeByName(node->GetChild(i), name))
                return found;
        }
        return nullptr;
    }

    bool ImportPackCar(const std::filesystem::path& carFile, const ea::string& carId,
        CarVisual& car)
    {
        GLTFImporterSettings settings;
        settings.assetName_ = carId.c_str();
        settings.mirrorX_ = false;
        settings.gpuResources_ = true;
        settings.cleanupRootNodes_ = false;
        auto importer = MakeShared<GLTFImporter>(context_, settings);
        const ea::string prefix = ea::string("Car/") + carId + "/";
        if (!importer->LoadFile(carFile.string().c_str()) || !importer->Process("", prefix, nullptr))
        {
            return AssetErrorExit(ea::string("Could not import pack car model: ") +
                carFile.string().c_str());
        }
        auto* prefab = GetSubsystem<ResourceCache>()->GetResource<PrefabResource>(prefix + "Prefab.prefab");
        if (!prefab)
            return AssetErrorExit("Pack car importer did not provide the selected car prefab");

        car.root = scene_->CreateChild(carId);
        Node* visualRoot = car.root->CreateChild("VisualRoot");
        // glTF is right-handed; the default importer mirrors X into engine
        // coordinates. Rotate 180 degrees around Y so the car faces +Z, which
        // also maps WHEEL_LF onto the simulation FL slot (-X, +Z).
        visualRoot->SetRotation(Quaternion(180.0f, Vector3::UP));
        InstantiateCarPrefab(prefab, visualRoot);

        // direct: rotate the original AC WHEEL_* nodes (named pivots already exist).
        // pivot/copy/reparent: insert an empty wrapper and reparent the wheel node,
        // matching the earlier experimental transform path.
        const char* wheelModeEnv = std::getenv("RD3_PACK_WHEEL_MODE");
        const std::string_view wheelMode = wheelModeEnv ? wheelModeEnv : "direct";
        const bool usePivotWheelDrive = wheelMode == "pivot" || wheelMode == "copy" ||
            wheelMode == "wrapper" || wheelMode == "reparent";
        car.worldDrive = !usePivotWheelDrive;

        static const char* wheelNames[4] = {"WHEEL_LF", "WHEEL_RF", "WHEEL_LR", "WHEEL_RR"};
        for (unsigned slot = 0; slot < 4; ++slot)
        {
            Node* wheel = FindNodeByName(car.root, ea::string(wheelNames[slot]));
            if (!wheel)
            {
                car.root->Remove();
                car.root = nullptr;
                return AssetErrorExit(ea::string("Pack car model is missing wheel node ") +
                    wheelNames[slot]);
            }
            const Vector3 center = wheel->GetWorldTransform().Translation();
            if (!std::isfinite(center.x_) || !std::isfinite(center.y_) || !std::isfinite(center.z_))
            {
                car.root->Remove();
                car.root = nullptr;
                return AssetErrorExit(ea::string("Pack car model has a non-finite wheel center for ") +
                    wheelNames[slot]);
            }
            if (usePivotWheelDrive)
            {
                Node* pivot = car.root->CreateChild(ea::string("Wheel") + ea::to_string(slot));
                pivot->SetPosition(center);
                car.wheels[slot] = pivot;
                wheel->SetParent(pivot);
            }
            else
            {
                car.wheels[slot] = wheel;
            }
            car.centers[slot] = center;
        }

        float bodyDrop = 0.0f;
        if (rd3_pack_car_body_drop(assetRoot_.c_str(), carId.c_str(), &bodyDrop) != 1)
        {
            car.root->Remove();
            car.root = nullptr;
            return AssetErrorExit(ea::string("Could not read pack car body offset: ") + rd3_last_error());
        }
        car.bodyDrop = std::isfinite(bodyDrop) ? bodyDrop : 0.0f;
        importers_.push_back(importer);
        URHO3D_LOGINFO("Imported pack car {}: wheel centers FL({:.3f},{:.3f},{:.3f}) "
            "FR({:.3f},{:.3f},{:.3f}) RL({:.3f},{:.3f},{:.3f}) RR({:.3f},{:.3f},{:.3f}), bodyDrop {:.3f}",
            carId.c_str(),
            car.centers[0].x_, car.centers[0].y_, car.centers[0].z_,
            car.centers[1].x_, car.centers[1].y_, car.centers[1].z_,
            car.centers[2].x_, car.centers[2].y_, car.centers[2].z_,
            car.centers[3].x_, car.centers[3].y_, car.centers[3].z_,
            car.bodyDrop);
        return true;
    }

    bool ImportCar(const std::filesystem::path& carFile, const ea::string& carId,
        bool packModel, CarVisual& car)
    {
        if (packModel)
            return ImportPackCar(carFile, carId, car);
        GLTFImporterSettings settings;
        settings.assetName_ = carId.c_str();
        settings.mirrorX_ = true;
        settings.gpuResources_ = true;
        auto importer = MakeShared<GLTFImporter>(context_, settings);
        const ea::string prefix = ea::string("Car/") + carId + "/";
        if (!importer->LoadFile(carFile.string().c_str()) || !importer->Process("", prefix, nullptr))
        {
            return AssetErrorExit(ea::string("Could not import car model: ") + carFile.string().c_str());
        }
        auto* prefab = GetSubsystem<ResourceCache>()->GetResource<PrefabResource>(prefix + "Prefab.prefab");
        if (!prefab)
            return AssetErrorExit("Car importer did not provide the selected car prefab");
        Rd3CarModelLayout layout{};
        if (rd3_car_model_layout(renderRoot_.string().c_str(), carId.c_str(), &layout) != 0)
            return AssetErrorExit(ea::string("Could not derive original wheel split for car ") + carId + ": " + rd3_last_error());
        car.root = InstantiateCarPrefab(prefab, scene_);
        ea::vector<Node*> modelNodes;
        car.root->GetChildrenWithComponent<StaticModel>(modelNodes, true);
        if (car.root->GetComponent<StaticModel>())
            modelNodes.push_back(car.root);
        if (modelNodes.size() != 1)
            return AssetErrorExit("The current primitive splitter expects one imported car mesh node");
        Node* modelNode = modelNodes.front();
        StaticModel* source = modelNode->GetComponent<StaticModel>();
        const unsigned geometryCount = source->GetNumGeometries();
        if (geometryCount < layout.body_count + layout.wheel_count)
            return AssetErrorExit("Imported car has fewer geometries than the core split");
        std::vector<Matrix3x4> partTransforms;
        if (!LoadCarPartTransforms(renderRoot_, carFile, geometryCount, partTransforms) ||
            !SplitCarVisual(car, layout, modelNode, source, partTransforms, carId))
            return false;
        importers_.push_back(importer);
        URHO3D_LOGINFO("Imported car model {}: {} body primitives, wheel groups [{}, {}, {}, {}]",
            carFile.string().c_str(), layout.body_count,
            layout.wheel_offsets[1] - layout.wheel_offsets[0],
            layout.wheel_offsets[2] - layout.wheel_offsets[1],
            layout.wheel_offsets[3] - layout.wheel_offsets[2],
            layout.wheel_offsets[4] - layout.wheel_offsets[3]);
        return true;
    }

    uint32_t racePhase_{RD3_RACE_COUNTDOWN};
    rd3::SteeringControl steering_;
    std::unique_ptr<rd3::DrivingDevice> drivingDevice_;
    bool raceMode_{};
    std::unique_ptr<Rd3Race, decltype(&rd3_race_destroy)> race_{nullptr, rd3_race_destroy};
    AppState state_{AppState::MainMenu};
    std::string assetRoot_;
    std::string trackId_{TRACK_ID};
    SharedPtr<Scene> scene_;
    Node* cameraNode_{};
    Camera* camera_{};
    std::filesystem::path renderRoot_;
    std::array<CarVisual, RD3_RACE_CARS> cars_{};
    std::array<std::string, RD3_RACE_CARS> carSlotIds_{};
    std::vector<std::string> availableCars_;
    std::string selectedCarId_{DEFAULT_CAR_ID};
    size_t selectedCarIndex_{};
    Text* carSelectLabel_{};
    CameraMode cameraMode_{CameraMode::Chase};
    bool cameraInitialized_{};
    Vector3 cameraAnchor_{Vector3::ZERO};
    float cameraAzimuth_{};
    float smoothedCameraSpeed_{};
    float lookBackAngle_{};
    float cameraFovBase_{45.0f};
    Text* hud_{};
    Window* hudPanel_{};
    Window* mainMenu_{};
    Window* pauseMenu_{};
    Window* resultsMenu_{};
    Text* resultsText_{};
    std::vector<SharedPtr<Model>> primitiveModels_;
    ea::vector<SharedPtr<GLTFImporter>> importers_;
    std::unique_ptr<Rd3Session, decltype(&rd3_destroy)> session_{nullptr, rd3_destroy};
};
}

URHO3D_DEFINE_APPLICATION_MAIN(Rd3Application)
