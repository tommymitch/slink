// The real plugin: SlinkProcessor::processBlock() with stereo output, driven as
// a host drives it. On top of slink-core this times the parameter reads, MIDI,
// gain, soft clipper, channel copy and the mesh-view snapshot.

#include "Engine.h"

#include "../plugin/Source/PluginProcessor.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace slink::bench
{
namespace
{

namespace ids = plugin::ids;

enum class Load { typical, typicalTimeScaled, heavy };

class PluginEngine final : public Engine
{
public:
    explicit PluginEngine (Load l) : load (l) {}

    void prepare (double newSampleRate, double physicsRateHz, int maxBlockSize) override
    {
        set (ids::physicsRate, (float) rateIndex (newSampleRate, physicsRateHz));

        if (load == Load::typicalTimeScaled)
            set (ids::timeMode, 1.0f);

        if (load == Load::heavy)
        {
            // Every optional part of the physics step: homing, gravity, and both the
            // smoothing and neighbour-damping passes (smoothing between 0 and 0.01).
            set (ids::smoothing, 0.005f);
            set (ids::homing, 0.01f);
            set (ids::gravity, 0.002f);
            set (ids::scanMode, 2.0f);   // spring stretch
        }

        processor.setRateAndBufferSizeDetails (newSampleRate, maxBlockSize);
        processor.prepareToPlay (newSampleRate, maxBlockSize);
        right.assign ((size_t) maxBlockSize, 0.0f);
        midi.ensureSize (1024);
    }

    void noteOn (int noteNumber, float velocity) override
    {
        midi.addEvent (juce::MidiMessage::noteOn (1, noteNumber, velocity), 0);
    }

    void process (float* output, int numSamples) override
    {
        if (load == Load::heavy)
        {
            // A knob and the mouse both moving, with new values every block.
            const float wobble = std::sin (0.05f * (float) blockCount++);
            set (ids::damping, 5.0e-4f + 1.0e-4f * wobble);
            processor.forceField (0.5f + 0.2f * wobble, 0.6f, 0.1f, 0.05f);
        }

        float* channels[] = { output, right.data() };
        juce::AudioBuffer<float> buffer (channels, 2, numSamples);   // refers to the data: no allocation
        processor.processBlock (buffer, midi);
        midi.clear();
    }

private:
    void set (const char* id, float value)
    {
        auto* p = processor.getState().getParameter (id);
        p->setValueNotifyingHost (p->convertTo0to1 (value));
    }

    /** The plugin offers a fixed list of rates, so refuse any other: running the
        nearest one instead would mislabel the result. */
    static int rateIndex (double sampleRate, double rate)
    {
        for (int i = 0; i < plugin::numPhysicsRates; ++i)
            if (juce::exactlyEqual (plugin::physicsRates[i] <= 0 ? sampleRate : plugin::physicsRates[i], rate))
                return i;

        std::fprintf (stderr, "the plugin has no %g Hz physics rate\n", rate);
        std::exit (1);
    }

    Load load;
    plugin::SlinkProcessor processor;
    juce::MidiBuffer midi;
    std::vector<float> right;
    int blockCount = 0;
};

} // namespace

std::unique_ptr<Engine> createPluginEngine()           { return std::make_unique<PluginEngine> (Load::typical); }
std::unique_ptr<Engine> createPluginTimeScaledEngine() { return std::make_unique<PluginEngine> (Load::typicalTimeScaled); }
std::unique_ptr<Engine> createPluginHeavyEngine()      { return std::make_unique<PluginEngine> (Load::heavy); }

} // namespace slink::bench
