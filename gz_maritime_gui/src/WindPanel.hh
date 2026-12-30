/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#ifndef GZ_SIM_MARITIME_GUI_WINDPANEL_HH_
#define GZ_SIM_MARITIME_GUI_WINDPANEL_HH_

#include <memory>

#include <QString>
#include <QStringList>
#include <QVariantMap>

#include <gz/sim/gui/GuiSystem.hh>

class QEvent;
class QObject;

namespace gz::sim::maritime_gui
{
  class WindPanelPrivate;

  /// \brief Change the world's wind, and see it.
  ///
  /// A GUI system with a panel. It reads the wind from its recipe on the
  /// world, which the GUI's copy of the ECM holds, and shows its values
  /// whoever changed them. Apply sends the keys the user changed as one
  /// gz.msgs.Param on `/world/<world>/wind/set`; the server applies a
  /// message whole or refuses it and logs why, and the panel sees a refusal
  /// as a recipe that did not change. The direction is the one the wind
  /// comes from, in degrees clockwise from north; a number takes a decimal
  /// point or a decimal comma, whatever the locale.
  ///
  /// The compass steers it by hand: drag the arrow to turn the flow, move
  /// the slider for its speed, and the panel steps the field there, rate
  /// limited, stopping if something else moves the field.
  ///
  /// It draws the wind as flow trails or a grid of arrows, coloured by
  /// speed, at a height above the water, sampled there with WindSampler so
  /// the profile with height shows, as LINE_LIST markers through
  /// MarkerManager. The arrows are redrawn when the recipe changes and a few
  /// times a second of simulation time while the wind changes on its own
  /// (gusts).
  ///
  /// A plugin added from the menu after the world is up missed the recipe;
  /// it then asks the world's state service once.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// Configuration, all optional:
  ///
  /// * `<display>`: `off` (default), `arrows` or `trails`.
  /// * `<max_speed>`: m/s of the colour map's last colour, default 20; not
  ///   positive is warned about and ignored. The speed slider spans it, and
  ///   further when the field is past it, and the mouse wheel over the
  ///   compass steps a twentieth of it.
  /// * `<on_vehicles>`: draw on each vehicle the apparent wind, a flat arrow
  ///   2 m above it: the wind there less the vehicle's velocity over the
  ///   ground, default false.
  /// * `<wind_sock>x y z</wind_sock>`: a wind sock whose pole stands at that
  ///   point; repeat it for several. `<sock_height>` is the poles' height,
  ///   default 3 m, and `<show_socks>` turns them off, default true.
  /// * `<extent>`: side of the area drawn, m, default 40, also used when
  ///   negative.
  /// * `<spacing>`: between two arrows, m, default 5, also used when not
  ///   positive.
  /// * `<center_x>`, `<center_y>`: centre of the area, default the origin.
  /// * `<height>`: m above the water the wind is drawn at, default 3.
  /// * `<scale>`: m of arrow per m/s, default 0.3.
  /// * `<particles>`: how many trails, default 400.
  /// * `<trail_length>`: points in a trail, default 8.
  /// * `<lifetime>`: s a particle lives, at most, default 4.
  /// * `<speedup>`: the particles move this many times the flow, default 1.
  /// * `<marker_service>`: MarkerManager's service, default `/marker`.
  class WindPanel : public gz::sim::GuiSystem
  {
    Q_OBJECT

    /// \brief The wind: available, model, speed, direction, speedGust,
    /// speedGustTime, directionGust, directionGustTime, referenceHeight
    /// and flowHeading.
    Q_PROPERTY(QVariantMap wind READ Wind NOTIFY WindChanged)

    /// \brief What became of the last change.
    Q_PROPERTY(QString status READ Status NOTIFY StatusChanged)

    /// \brief How the field is drawn: off, arrows or trails.
    Q_PROPERTY(QString display READ CurrentDisplay NOTIFY ArrowsChanged)

    /// \brief The speed the colour map's last colour stands for, m/s; the
    /// speed slider spans it, and further when the field is past it.
    Q_PROPERTY(double maxSpeed READ MaxSpeed NOTIFY ArrowsChanged)

    /// \brief The colour map's stops, slowest first, as #rrggbb.
    Q_PROPERTY(QStringList legend READ Legend NOTIFY ArrowsChanged)

    /// \brief Side of the grid, m.
    Q_PROPERTY(double extent READ Extent NOTIFY ArrowsChanged)

    /// \brief Distance between two arrows, m.
    Q_PROPERTY(double spacing READ Spacing NOTIFY ArrowsChanged)

    /// \brief Height above the water the arrows are drawn at, m.
    Q_PROPERTY(double height READ Height NOTIFY ArrowsChanged)

    /// \brief m of arrow per m/s.
    Q_PROPERTY(double scale READ Scale CONSTANT)

    /// \brief Draw on each vehicle the apparent wind.
    Q_PROPERTY(bool onVehicles READ OnVehicles WRITE SetOnVehicles
               NOTIFY ArrowsChanged)

    /// \brief Draw the wind socks.
    Q_PROPERTY(bool showSocks READ ShowSocks WRITE SetShowSocks
               NOTIFY ArrowsChanged)

    /// \brief Whether the configuration placed any wind sock.
    Q_PROPERTY(bool hasSocks READ HasSocks CONSTANT)

    /// \brief Constructor.
    public: WindPanel();

    /// \brief Destructor.
    public: ~WindPanel() override;

    // Documentation inherited.
    public: void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;

    // Documentation inherited.
    public: void Update(const UpdateInfo &_info,
                        EntityComponentManager &_ecm) override;

    /// \brief Send the edited keys that differ from the recipe, stopping
    /// any steering first so the change is not taken for someone else's.
    /// \param[in] _edits The fields the user edited, their text by key:
    /// speed, direction, speed_gust, speed_gust_time, direction_gust,
    /// direction_gust_time.
    /// \return True when the message was sent, or there was nothing to
    /// send; false when a field is not a number, and nothing was sent.
    public: Q_INVOKABLE bool Apply(const QVariantMap &_edits);

    /// \brief Draw the field another way.
    /// \param[in] _display off, arrows or trails.
    public: Q_INVOKABLE void SetDisplay(const QString &_display);

    /// \brief Set the colour map's maximum speed from a field's text.
    /// \param[in] _text m/s.
    public: Q_INVOKABLE void SetMaxSpeed(const QString &_text);

    /// \brief Steer the field by hand towards a speed and the heading the
    /// flow goes towards, ramping there.
    /// \param[in] _speed m/s.
    /// \param[in] _flowHeading Degrees clockwise from north the flow goes
    /// towards, whatever the field's own convention.
    public: Q_INVOKABLE void SteerFlow(double _speed, double _flowHeading);

    /// \brief Steer the speed alone; a heading on its way keeps going.
    /// \param[in] _speed m/s.
    public: Q_INVOKABLE void SteerSpeed(double _speed);

    /// \brief Steer the flow's heading alone; a speed on its way keeps
    /// going.
    /// \param[in] _flowHeading Degrees clockwise from north the flow goes
    /// towards.
    public: Q_INVOKABLE void SteerHeading(double _flowHeading);

    /// \brief Set the side of the grid from a field's text.
    /// \param[in] _text m.
    public: Q_INVOKABLE void SetExtent(const QString &_text);

    /// \brief Set the distance between two arrows from a field's text.
    /// \param[in] _text m.
    public: Q_INVOKABLE void SetSpacing(const QString &_text);

    /// \brief Set the arrows' height above the water from a field's text.
    /// \param[in] _text m.
    public: Q_INVOKABLE void SetHeight(const QString &_text);

    /// \brief The wind, for the panel.
    /// \return Its values.
    public: QVariantMap Wind() const;

    /// \brief What became of the last change.
    /// \return A short sentence, empty when nothing was sent.
    public: QString Status() const;

    /// \brief How the field is drawn.
    /// \return off, arrows or trails.
    public: QString CurrentDisplay() const;

    /// \brief The colour map's maximum speed.
    /// \return m/s.
    public: double MaxSpeed() const;

    /// \brief The colour map's stops.
    /// \return #rrggbb, slowest first.
    public: QStringList Legend() const;

    /// \brief Side of the grid.
    /// \return m.
    public: double Extent() const;

    /// \brief Distance between two arrows.
    /// \return m.
    public: double Spacing() const;

    /// \brief Height above the water the arrows are drawn at.
    /// \return m.
    public: double Height() const;

    /// \brief m of arrow per m/s.
    /// \return The scale.
    public: double Scale() const;

    /// \brief Whether the vehicles' apparent wind is drawn.
    /// \return True if it is.
    public: bool OnVehicles() const;

    /// \brief Draw the vehicles' apparent wind or not.
    /// \param[in] _on True for on.
    public: void SetOnVehicles(bool _on);

    /// \brief Whether the wind socks are drawn.
    /// \return True if they are.
    public: bool ShowSocks() const;

    /// \brief Draw the wind socks or not.
    /// \param[in] _show True to draw them.
    public: void SetShowSocks(bool _show);

    /// \brief Whether the configuration placed any wind sock.
    /// \return True if it did.
    public: bool HasSocks() const;

    /// \brief The wind's values changed.
    signals: void WindChanged();

    /// \brief The status changed.
    signals: void StatusChanged();

    /// \brief Another panel started steering this field, so an edit the
    /// user typed but never applied is stale.
    signals: void EditsStale();

    /// \brief Catch the steering events the other panels send to the main
    /// window.
    /// \param[in] _obj The object the event is for.
    /// \param[in] _event The event.
    /// \return Whether the event was taken.
    public: bool eventFilter(QObject *_obj, QEvent *_event) override;

    /// \brief An arrow setting changed.
    signals: void ArrowsChanged();

    /// \brief Private data pointer.
    private: std::unique_ptr<WindPanelPrivate> dataPtr;
  };
}

#endif  // GZ_SIM_MARITIME_GUI_WINDPANEL_HH_
