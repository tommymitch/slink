#pragma once

#include <juce_audio_utils/juce_audio_utils.h>

#include <array>

#include "MeshView.h"
#include "PluginProcessor.h"

namespace slink::plugin
{

/** Bare-bones listening editor: the mesh view (touch it with the mouse: grab,
    push or pull; touch and view controls are display-only, not parameters),
    JUCE's generic parameter editor, a status line (physics rate in use,
    and whether the stability guard is limiting the spring) and an on-screen keyboard. */
class SlinkEditor final : public juce::AudioProcessorEditor,
                          private juce::Timer
{
public:
    explicit SlinkEditor (SlinkProcessor&);
    ~SlinkEditor() override;

    void paint (juce::Graphics&) override;
    void resized() override;

private:
    void timerCallback() override;

    SlinkProcessor& slinkProcessor;
    MeshView meshView;
    juce::Slider exaggeration;
    juce::Label exaggerationLabel;
    juce::ComboBox touchMode;
    juce::Slider touchSize;
    juce::Label touchSizeLabel;
    juce::Slider strength;
    juce::Label strengthLabel;
    juce::Label edgesLabel;
    std::array<juce::TextButton, 3> edgeButtons;   // radio group, in slink::EdgeMode order
    juce::ParameterAttachment edgesAttachment;
    juce::TextButton resetButton { "Reset mesh" };
    juce::GenericAudioProcessorEditor generic;
    juce::Label status;
    juce::MidiKeyboardComponent keyboard;
    juce::TooltipWindow tooltips { this };

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (SlinkEditor)
};

} // namespace slink::plugin
