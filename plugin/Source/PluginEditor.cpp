#include "PluginEditor.h"

namespace slink::plugin
{

SlinkEditor::SlinkEditor (SlinkProcessor& p)
    : AudioProcessorEditor (p),
      slinkProcessor (p),
      meshView (p.getTopology(), p.getSnapshot()),
      edgesAttachment (*p.getState().getParameter (ids::edges), [this] (float value)
      {
          edgeButtons[(size_t) std::clamp ((int) std::lround (value), 0, 2)].setToggleState (true, juce::dontSendNotification);
      }),
      generic (p),
      keyboard (p.getKeyboardState(), juce::MidiKeyboardComponent::horizontalKeyboard)
{
    addAndMakeVisible (meshView);

    // Display only (not a plugin parameter): motion is small next to the mesh.
    exaggeration.setSliderStyle (juce::Slider::LinearHorizontal);
    exaggeration.setTextBoxStyle (juce::Slider::TextBoxRight, false, 50, 20);
    exaggeration.setRange (1.0, 20.0, 0.1);
    exaggeration.setSkewFactorFromMidPoint (5.0);
    exaggeration.setTextValueSuffix ("x");
    exaggeration.onValueChange = [this] { meshView.setExaggeration ((float) exaggeration.getValue()); };
    exaggeration.setValue (4.0);
    addAndMakeVisible (exaggeration);

    exaggerationLabel.setText ("View exaggeration", juce::dontSendNotification);
    exaggerationLabel.setFont (juce::FontOptions (13.0f));
    addAndMakeVisible (exaggerationLabel);

    // Touch (display-only settings, like the exaggeration; see ToDo.md backlog).
    auto& proc = slinkProcessor;   // captured directly: the view may call onRelease while the editor is being destroyed
    meshView.onGrab    = [&proc] (std::uint32_t lump, float radius) { proc.grab (lump, radius); };
    meshView.onDrag    = [&proc] (float dx, float dy) { proc.drag (dx, dy); };
    meshView.onRelease = [&proc] { proc.release(); };
    meshView.onField   = [this] (float x, float y)
    {
        // Strength is the field's acceleration per unit mass, in the same units as gravity.
        const float a = (float) strength.getValue();
        slinkProcessor.forceField (x, y, meshView.getTouchRadius(),
                                   meshView.getTouchMode() == MeshView::TouchMode::pull ? -a : a);
    };

    touchMode.addItemList ({ "Grab", "Push", "Pull" }, 1);
    touchMode.onChange = [this]
    {
        const auto mode = (MeshView::TouchMode) std::clamp (touchMode.getSelectedItemIndex(), 0, 2);
        meshView.setTouchMode (mode);
        strength.setEnabled (mode != MeshView::TouchMode::grab);
        strengthLabel.setEnabled (strength.isEnabled());
    };
    touchMode.setTooltip ("Grab: drag the mesh. Push / pull: hold to push lumps away from (or pull them towards) the mouse; drag to stir");
    addAndMakeVisible (touchMode);

    touchSize.setSliderStyle (juce::Slider::LinearHorizontal);
    touchSize.setTextBoxStyle (juce::Slider::TextBoxRight, false, 50, 20);
    touchSize.setRange (0.005, 0.2, 0.001);
    touchSize.setSkewFactorFromMidPoint (0.05);
    touchSize.onValueChange = [this] { meshView.setTouchRadius ((float) touchSize.getValue()); };
    touchSize.setValue (0.05);
    touchSize.setTooltip ("Radius of the touch (the mesh is 1 across)");
    addAndMakeVisible (touchSize);

    touchSizeLabel.setText ("Size", juce::dontSendNotification);
    touchSizeLabel.setFont (juce::FontOptions (13.0f));
    addAndMakeVisible (touchSizeLabel);

    strength.setSliderStyle (juce::Slider::LinearHorizontal);
    strength.setTextBoxStyle (juce::Slider::TextBoxRight, false, 50, 20);
    strength.setRange (0.001, 1.0, 0.001);
    strength.setSkewFactorFromMidPoint (0.05);
    strength.setValue (0.1);
    strength.setTooltip ("Push / pull strength. Pull at 0.3 is about as loud as a full-velocity note; push is gentler");
    addAndMakeVisible (strength);

    strengthLabel.setText ("Push / pull strength", juce::dontSendNotification);
    strengthLabel.setFont (juce::FontOptions (13.0f));
    addAndMakeVisible (strengthLabel);

    touchMode.setSelectedItemIndex (0, juce::sendNotificationSync);   // after strength exists: onChange sets its enablement

    edgesLabel.setText ("Edges", juce::dontSendNotification);
    edgesLabel.setFont (juce::FontOptions (13.0f));
    addAndMakeVisible (edgesLabel);

    const char* edgeNames[] = { "Pinned", "Free", "Floating" };
    const char* edgeTips[] = { "The rim and hub are fixed in place",
                               "The rim and hub are let go: the mesh collapses into the centre and churns",
                               "The rim and hub are let go but the tension stays: the mesh keeps its shape and its edges ring" };
    for (size_t i = 0; i < edgeButtons.size(); ++i)
    {
        auto& b = edgeButtons[i];
        b.setButtonText (edgeNames[i]);
        b.setTooltip (edgeTips[i]);
        b.setClickingTogglesState (true);
        b.setRadioGroupId (1);
        b.setConnectedEdges ((i > 0 ? juce::Button::ConnectedOnLeft : 0)
                             | (i + 1 < edgeButtons.size() ? juce::Button::ConnectedOnRight : 0));
        b.onClick = [this, i]
        {
            if (edgeButtons[i].getToggleState())
                edgesAttachment.setValueAsCompleteGesture ((float) i);
        };
        addAndMakeVisible (b);
    }
    edgesAttachment.sendInitialUpdate();

    resetButton.onClick = [this] { slinkProcessor.requestReset(); };
    addAndMakeVisible (resetButton);

    addAndMakeVisible (generic);

    status.setJustificationType (juce::Justification::centredLeft);
    status.setFont (juce::FontOptions (13.0f));
    addAndMakeVisible (status);

    keyboard.setAvailableRange (24, 108);
    keyboard.setLowestVisibleKey (36);
    keyboard.setKeyWidth (16.0f);
    addAndMakeVisible (keyboard);

    setResizable (true, true);
    setResizeLimits (760, 460, 2400, 1600);
    setSize (980, 600);

    startTimerHz (10);
}

SlinkEditor::~SlinkEditor() = default;

void SlinkEditor::paint (juce::Graphics& g)
{
    g.fillAll (getLookAndFeel().findColour (juce::ResizableWindow::backgroundColourId));
}

void SlinkEditor::resized()
{
    auto r = getLocalBounds();
    keyboard.setBounds (r.removeFromBottom (80));
    status.setBounds (r.removeFromBottom (26).reduced (8, 2));

    // Mesh view on the left (square as space allows), parameters on the right.
    auto left = r.removeFromLeft (std::max (r.getWidth() - 420, r.getWidth() / 2));
    auto touchRow = left.removeFromBottom (28).reduced (8, 3);
    auto strengthRow = left.removeFromBottom (28).reduced (8, 3);
    auto viewRow = left.removeFromBottom (28).reduced (8, 3);
    auto edgesRow = left.removeFromBottom (28).reduced (8, 3);
    resetButton.setBounds (touchRow.removeFromRight (100));
    touchRow.removeFromRight (8);
    touchMode.setBounds (touchRow.removeFromLeft (90));
    touchRow.removeFromLeft (8);
    touchSizeLabel.setBounds (touchRow.removeFromLeft (34));
    touchSize.setBounds (touchRow);
    strengthRow.removeFromRight (108);
    strengthLabel.setBounds (strengthRow.removeFromLeft (120));
    strength.setBounds (strengthRow);
    viewRow.removeFromRight (108);
    exaggerationLabel.setBounds (viewRow.removeFromLeft (120));
    exaggeration.setBounds (viewRow);
    edgesRow.removeFromRight (108);
    edgesLabel.setBounds (edgesRow.removeFromLeft (120));
    const int edgeWidth = edgesRow.getWidth() / (int) edgeButtons.size();
    for (auto& b : edgeButtons)
        b.setBounds (edgesRow.removeFromLeft (edgeWidth));
    meshView.setBounds (left);
    generic.setBounds (r);
}

void SlinkEditor::timerCallback()
{
    const auto rate = slinkProcessor.getCurrentPhysicsRate();
    const auto requested = slinkProcessor.getRequestedSpring();
    const auto effective = slinkProcessor.getEffectiveSpring();

    juce::String text = "Physics: " + juce::String ((int) std::round (rate)) + " steps/s";
    if (effective < requested * 0.999f)
    {
        text << "   |   Stability guard: spring limited to " << juce::String (effective, effective < 10 ? 3 : 1);
        status.setColour (juce::Label::textColourId, juce::Colours::orange);
    }
    else
    {
        status.setColour (juce::Label::textColourId, juce::Colours::lightgrey);
    }
    status.setText (text, juce::dontSendNotification);
}

} // namespace slink::plugin
