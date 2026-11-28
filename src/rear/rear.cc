#include <bms/can_messages.hh>
#include <bms/common.hh>
#include <bms/error.hh>
#include <config.hh>
#include <dti.hh>
#include <freertos.hh>
#include <front/can_messages.hh>
#include <front/shutdown.hh>
#include <hal.hh>
#include <hal/can.hh>
#include <hal/gpio.hh>
#include <i2c.hh>
#include <precharge/can_messages.hh>
#include <precharge/state.hh>
#include <rear/can_messages.hh>
#include <rear/fuse.hh>
#include <rear/online.hh>
#include <rear/shutdown.hh>
#include <stm32f103xb.h>
#include <time_tracked.hh>
#include <util/flag_bitset.hh>
#include <util/stream.hh>
#include <util/type_traits.hh>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

using namespace rear;

namespace {

/**
 * @brief Control task scheduling period in milliseconds.
 */
constexpr std::uint32_t k_control_period = 10;

/**
 * @brief The period for which to keep TS activation latched when a prevention flag is set in milliseconds.
 *
 * This should ideally be kept below the BMS' shutdown assert delay (200 ms) to allow for the inverter's power to be cut
 * before the BMS activates its hard shutdown circuit and opens the AIRs.
 */
constexpr std::uint32_t k_prevention_grace_period = 50;

/*
 * BMS OK handling.
 *
 * The BMS OK output is currently not wired into the hardware shutdown latch, so the rear's sample of it is the only
 * path by which a BMS fault deactivates TS. Inverter switching noise during TS-active running causes spurious segment
 * undertemperature and unreliable measurement faults, which retrigger the BMS often enough under load that BMS OK can
 * stay low for an entire run. The rear therefore looks at why the BMS is faulting, using the master and segment flags
 * it receives over CAN:
 *
 * - If a serious fault (any master flag other than SegmentError, or any segment flag other than the noise-prone ones)
 *   has been reported within k_bms_fault_memory, BMS OK low is acted on immediately (subject to the usual prevention
 *   grace period).
 * - Otherwise, if a noise-prone fault has been reported within k_bms_fault_memory, BMS OK low is ignored.
 * - Otherwise the reason is unknown, and BMS OK low is only acted on once it has been continuously low for
 *   k_bms_ok_low_delay. This also rides out short glitches on the sense pin itself.
 *
 * Whenever BMS OK low is being ignored, it is masked for shutdown cause computation (so downstream opens are still
 * detected) but still reported in the shutdown causes seen telemetry.
 */

/**
 * @brief The time in milliseconds that BMS OK must be continuously low with no known reason before it is acted on.
 */
constexpr std::uint32_t k_bms_ok_low_delay = 5000;

/**
 * @brief The time in milliseconds for which a reported BMS fault reason is remembered.
 *
 * The BMS holds BMS OK low for 1 s after its faults clear, so this must comfortably exceed that.
 */
constexpr std::uint32_t k_bms_fault_memory = 3000;

/**
 * @brief Segment faults known to be produced by switching noise during TS-active running, which are ignored as a
 * reason for BMS OK being low. Disconnected is also excluded here since unfitted segment slots always report it; a
 * fitted segment disconnecting is caught by the master's BadSegmentCount flag instead.
 */
constexpr bms::SegmentErrorFlags k_bms_noise_segment_errors(bms::SegmentError::Undertemperature,
                                                            bms::SegmentError::UnreliableMeasurement);

/**
 * @brief The voltage threshold to consider a fuse working relative to the maximum measured LVS voltage in millivolts.
 */
constexpr std::uint16_t k_fuse_threshold = 5000;

/**
 * @brief The motor speed below which increases in throttle are ramped in, in ERPM (200 RPM for the EMRAX 228).
 *
 * Stepping torque in at standstill winds up the driveline (CVs and spool) before the tyres move, which then springs
 * back against the motor and oscillates. Ramping the throttle in gives a soft take-up instead. Decreases in throttle
 * are always applied immediately, and above this speed throttle is applied without any ramp.
 */
constexpr std::int32_t k_low_speed_ramp_erpm = 2000;

/**
 * @brief The time to ramp the throttle from zero to full below k_low_speed_ramp_erpm in milliseconds.
 */
constexpr std::uint32_t k_low_speed_ramp_time = 300;

/**
 * @brief The maximum throttle increase (in 0.1% units) per control period whilst ramping at low speed.
 */
constexpr std::uint16_t k_low_speed_ramp_step = 1000 * k_control_period / k_low_speed_ramp_time;

/**
 * @brief The configured baud rate of the radio's UART.
 */
constexpr std::uint32_t k_radio_baud = 115200;

/**
 * @brief Telemetry radio send period in milliseconds.
 */
constexpr std::uint32_t k_radio_period = 100;

/**
 * @brief Hard-coded value of the 3V3 rail powering the STM's ADC in 1 mV resolution.
 */
constexpr std::uint32_t k_mcu_vref = 3300;

/**
 * @brief The BMS master's segment slot count, matching its k_max_segment_count, and the per-segment cell and
 * thermistor counts.
 */
constexpr std::size_t k_bms_segment_count = 10;
constexpr std::size_t k_bms_cell_count = bms::k_cell_count;
constexpr std::size_t k_bms_temperature_count = bms::k_thermistor_count;

/**
 * @brief I2C address of the GPIO expander.
 */
constexpr std::uint8_t k_expander_address = 0x20;

/**
 * @brief I2C pins for GPIO expander.
 */
constexpr hal::gpio::Descriptor k_scl(hal::gpio::Port::B, 6);
constexpr hal::gpio::Descriptor k_sda(hal::gpio::Port::B, 7);

/**
 * @brief General pins.
 */
constexpr hal::gpio::Descriptor k_dti_ok_sample(hal::gpio::Port::B, 2);
constexpr hal::gpio::Descriptor k_brake_switch(hal::gpio::Port::B, 10);

/**
 * @brief UART pins for telemetry radio.
 */
constexpr hal::gpio::Descriptor k_radio_tx(hal::gpio::Port::A, 9);
constexpr hal::gpio::Descriptor k_radio_rx(hal::gpio::Port::A, 10);
constexpr hal::gpio::Descriptor k_radio_cts(hal::gpio::Port::A, 11);
constexpr hal::gpio::Descriptor k_radio_rts(hal::gpio::Port::A, 12);

// Ensure that the status message can be sent at the correct rate.
static_assert(config::k_status_period % k_control_period == 0);

enum class ExpanderRegister : std::uint8_t {
    InputPort0 = 0x00,
    InputPort1 = 0x01,
    OutputPort0 = 0x02,
    OutputPort1 = 0x03,
    PolarityPort0 = 0x04,
    PolarityPort1 = 0x05,
    ConfigurationPort0 = 0x06,
    ConfigurationPort1 = 0x07,
};

enum class RearShutdownSample : std::uint16_t {
    Latch = 0,
    RightEstop = 1,
    Hvd = 2,
    FrontOutput = 3,
    Aux = 4,
    Tsms = 5,
    LeftEstop = 6,
    Bspd = 7,
    BmsOk = 8,
    DtiOk = 9,
    ImdOk = 10,
};

using RearShutdownSamples = util::FlagBitset<RearShutdownSample>;

struct RadioData {
    // Distribution.
    OnlineFlags online_flags;
    FuseBitset fuse_bitset;
    std::uint16_t lvs_min_voltage;
    std::uint16_t lvs_max_voltage;
    ShutdownCircuitOpenCause shutdown_open_cause;
    TsPreventionFlags ts_prevention_flags;
    RtdPreventionFlags rtd_prevention_flags;

    // Inverter.
    std::int16_t inverter_input_voltage;
    std::int16_t motor_current;
    std::int32_t motor_erpm;
    std::optional<dti::GeneralData3> inverter_gd3;

    // APPS.
    std::optional<front::ThrottleMessage> front_throttle;

    // Precharge.
    std::optional<precharge::StatusMessage> precharge_status;

    // BMS.
    std::optional<bms::MasterStatusMessage> bms_status;
    std::int32_t positive_current;
    std::int32_t negative_current;
    std::uint16_t min_cell_voltage;
    std::uint16_t max_cell_voltage;
    std::int8_t min_cell_temperature;
    std::int8_t max_cell_temperature;

    // Brake switch.
    bool brake_pressed;
};

// Single-entry queue for consistent radio data.
freertos::Queue<RadioData, 1> s_radio_data;

// Everything the control task has seen since the radio task last sent a frame. The control task runs every 10 ms but
// the radio only sends every 100 ms, so without these a flag set for less than a radio period would never be seen in
// telemetry. Purely diagnostic - nothing reads these to make decisions.
std::atomic<TsPreventionFlags::type_t> s_ts_prevention_seen;
std::atomic<RtdPreventionFlags::type_t> s_rtd_prevention_seen;
std::atomic<std::uint16_t> s_shutdown_causes_seen;
std::atomic<FuseBitset::type_t> s_blown_fuses_seen;

// Total number of failed GPIO expander reads.
std::atomic<std::uint32_t> s_expander_error_count;

// Latest readings from each BMS segment, which the master sends one segment at a time. Purely for telemetry, like the
// seen flags above. Written from the CAN receive interrupt, so read in a critical section.
struct SegmentReadings {
    bms::SegmentErrorFlags error_flags{bms::SegmentError::Disconnected};
    std::uint16_t degraded_bitset{};
    std::uint16_t balance_bitset{};
    std::uint16_t max_correction{};
    std::array<std::uint16_t, k_bms_cell_count> cell_voltages{};
    std::array<std::int8_t, k_bms_temperature_count> temperatures{};
};
std::array<SegmentReadings, k_bms_segment_count> s_segments;

// I2C state machine for GPIO expander.
i2c::StateMachine s_i2c_sm(i2c::Bus::_1, i2c::Speed::_100);

freertos::Task<256> s_control_task;
freertos::Task<256> s_radio_task;
freertos::Task<128> s_swd_task;

ShutdownCircuitOpenCause compute_shutdown_open_cause(const std::optional<front::StatusMessage> &front_status,
                                                     RearShutdownSamples rear_samples) {
    // Shutdown input from LVMS and BSPD.
    if (rear_samples.is_clear(RearShutdownSample::Bspd)) {
        // TODO: We currently can't detect whether shutdown is present before the BSPD or not, hence we return a generic
        // rear shutdown input reason instead of BSPD.
        return ShutdownCircuitOpenCause::RearInput;
    }

    // Front. If the front is offline, then we ignore its individual samples and only look at its overall output which
    // is sampled at the rear.
    if (front_status) {
        if (front_status->shutdown_samples.is_clear(front::ShutdownSample::EmergencyStop)) {
            return ShutdownCircuitOpenCause::FrontEstop;
        }
        if (front_status->shutdown_samples.is_clear(front::ShutdownSample::BrakeOverTravel)) {
            return ShutdownCircuitOpenCause::BrakeOverTravel;
        }
        if (front_status->shutdown_samples.is_clear(front::ShutdownSample::InertiaSwitch)) {
            return ShutdownCircuitOpenCause::InertiaSwitch;
        }
        // if (front_status->shutdown_samples.is_clear(front::ShutdownSample::Auxiliary)) {
        //     return ShutdownCircuitOpenCause::FrontAuxiliary;
        // }
    }
    if (rear_samples.is_clear(RearShutdownSample::FrontOutput)) {
        // Signal not getting from front even though over CAN, front is reporting all ok, or is offline.
        return ShutdownCircuitOpenCause::FrontOutput;
    }

    // Shutdown latch.
    if (rear_samples.is_clear(RearShutdownSample::BmsOk)) {
        return ShutdownCircuitOpenCause::BmsLatch;
    }
    if (rear_samples.is_clear(RearShutdownSample::ImdOk)) {
        return ShutdownCircuitOpenCause::ImdLatch;
    }
    // if (rear_samples.is_clear(RearShutdownSample::DtiOk)) {
    //     return ShutdownCircuitOpenCause::InverterInterlock;
    // }
    if (rear_samples.is_clear(RearShutdownSample::Latch)) {
        return ShutdownCircuitOpenCause::ShutdownLatchFailure;
    }

    // Rear E-stops.
    if (rear_samples.is_clear(RearShutdownSample::LeftEstop)) {
        return ShutdownCircuitOpenCause::LeftEstop;
    }
    if (rear_samples.is_clear(RearShutdownSample::RightEstop)) {
        return ShutdownCircuitOpenCause::RightEstop;
    }

    // High voltage disconnect interlock.
    if (rear_samples.is_clear(RearShutdownSample::Hvd)) {
        return ShutdownCircuitOpenCause::HvdInterlock;
    }

    // Shutdown on rear auxiliary connector.
    if (rear_samples.is_clear(RearShutdownSample::Aux)) {
        return ShutdownCircuitOpenCause::RearAuxiliary;
    }

    // Tractive system master switch.
    if (rear_samples.is_clear(RearShutdownSample::Tsms)) {
        return ShutdownCircuitOpenCause::Tsms;
    }
    return ShutdownCircuitOpenCause::None;
}

bool is_precharge_state_good(precharge::State state) {
    switch (state) {
    case precharge::State::Standby:
    case precharge::State::Precharge:
    case precharge::State::PrechargeHold:
    case precharge::State::Active:
        return true;
    default:
        return false;
    }
}

bool is_inverter_fault_good(dti::FaultCode fault_code) {
    switch (fault_code) {
    case dti::FaultCode::NoFaults:
    case dti::FaultCode::Undervoltage:
        return true;
    default:
        return false;
    }
}

bool expander_wait() {
    const bool timeout = freertos::notify_take(1, true, pdMS_TO_TICKS(2)) == 0;
    const auto state = s_i2c_sm.state();
    if (!timeout && (state == i2c::State::Idle || state == i2c::State::NoAck)) {
        if (state == i2c::State::NoAck) {
            ++s_expander_error_count;
        }
        return state == i2c::State::Idle;
    }
    ++s_expander_error_count;
    // Reset the I2C peripheral.
    s_i2c_sm.init();
    return false;
}

std::optional<std::uint8_t> expander_read(ExpanderRegister reg) {
    std::array data{
        static_cast<std::uint8_t>(reg),
    };
    s_i2c_sm.start_write(k_expander_address, data, false);
    if (!expander_wait()) {
        return std::nullopt;
    }
    s_i2c_sm.start_read(k_expander_address, data, true);
    if (!expander_wait()) {
        return std::nullopt;
    }
    return data[0];
}

bool expander_write(ExpanderRegister reg, std::uint8_t value) {
    std::array data{
        static_cast<std::uint8_t>(reg),
        value,
    };
    s_i2c_sm.start_write(k_expander_address, data, true);
    return expander_wait();
}

std::uint16_t preload_floor(std::int32_t erpm) {
    // Preload disabled (was 15% below 100 RPM, linearly decreasing up to 300 RPM).
    constexpr std::int32_t full_erpm = 1000;
    constexpr std::int32_t zero_erpm = 3000;
    constexpr std::uint16_t preload_percentage = 0;
    if (erpm <= full_erpm) {
        return preload_percentage;
    }
    if (erpm >= zero_erpm) {
        return 0;
    }
    return static_cast<std::uint16_t>(preload_percentage * (zero_erpm - erpm) / (zero_erpm - full_erpm));
}

/**
 * @brief The control task is the main coordination task of the rear distribution, and therefore of the whole car.
 *
 * The task's operation can be summarised as doing the following:
 * - Takes in data over CAN from all other components of the car.
 * - Samples local signals such as fuse voltages, series shutdown levels, the IMD, and brake switch signals.
 * - Derives fuse statuses and shutdown circuit state.
 * - Decides whether the TS and RTD states can be active.
 * - Sends control messages to the precharge and inverter.
 */
void control_task(void *) {
    // Initialise CAN on port B.
    hal::can::init(hal::can::Port::B, config::k_can_speed, 2);

    // Data from the front distribution.
    static TimeTracked<front::StatusMessage> front_status_tracked;
    static TimeTracked<front::ThrottleMessage, config::can_timeout(config::k_throttle_period)> front_throttle_tracked;
    static std::array<std::uint16_t, 7> front_lvs_voltages{};

    // Data from the precharge board.
    static TimeTracked<precharge::StatusMessage> precharge_status_tracked;

    // Data from the inverter. We assume that the inverter GD3 message is correctly configured to the same
    // k_status_period as every other message.
    static std::atomic<std::int16_t> inverter_input_voltage;
    static std::atomic<std::int16_t> motor_current;
    static std::atomic<std::int32_t> motor_erpm;
    static TimeTracked<dti::GeneralData3> inverter_gd3_tracked;

    // Data from the BMS.
    static TimeTracked<bms::MasterStatusMessage> bms_status_tracked;
    static std::atomic<std::int32_t> positive_current;
    static std::atomic<std::int32_t> negative_current;
    static std::atomic<std::uint16_t> min_cell_voltage;
    static std::atomic<std::uint16_t> max_cell_voltage;
    static std::atomic<std::int8_t> min_cell_temperature;
    static std::atomic<std::int8_t> max_cell_temperature;

    // Setup front distribution CAN listeners.
    hal::can::listen<front::StatusMessage, [](const front::StatusMessage &message) {
        front_status_tracked.receive_isr(message);
    }>(config::k_front_can_id, 0);
    hal::can::listen<front::ThrottleMessage, [](const front::ThrottleMessage &message) {
        front_throttle_tracked.receive_isr(message);
    }>(config::k_front_can_id, 1);
    hal::can::listen<front::LvsSampleMessage1, [](const front::LvsSampleMessage1 &message) {
        front_lvs_voltages[0] = message.rtd_voltage;
        front_lvs_voltages[1] = message.apps_1_voltage;
        front_lvs_voltages[2] = message.apps_2_voltage;
        front_lvs_voltages[3] = message.front_voltage;
    }>(config::k_front_can_id, 2);
    hal::can::listen<front::LvsSampleMessage2, [](const front::LvsSampleMessage2 &message) {
        front_lvs_voltages[4] = message.dwin_voltage;
        front_lvs_voltages[5] = message.aux_1_voltage;
        front_lvs_voltages[6] = message.aux_2_voltage;
    }>(config::k_front_can_id, 3);

    // Setup precharge CAN listener.
    hal::can::listen<precharge::StatusMessage, [](const precharge::StatusMessage &message) {
        precharge_status_tracked.receive_isr(message);
    }>(config::k_precharge_can_id, 4);

    // Setup inverter CAN listeners.
    hal::can::listen<dti::GeneralData1, [](const dti::GeneralData1 &message) {
        inverter_input_voltage.store(message.input_voltage);
        motor_erpm.store(message.erpm);
    }>(config::k_dti_can_id, 5);
    hal::can::listen<dti::GeneralData2, [](const dti::GeneralData2 &message) {
        motor_current.store(message.ac_current);
    }>(config::k_dti_can_id, 6);
    hal::can::listen<dti::GeneralData3, [](const dti::GeneralData3 &message) {
        inverter_gd3_tracked.receive_isr(message);
    }>(config::k_dti_can_id, 7);

    // Setup BMS CAN listeners.
    hal::can::listen<bms::MasterStatusMessage, [](const bms::MasterStatusMessage &message) {
        bms_status_tracked.receive_isr(message);
    }>(config::k_bms_can_id, 8);
    hal::can::listen<bms::MasterCurrentMessage, [](const bms::MasterCurrentMessage &message) {
        positive_current.store(message.positive_current);
        negative_current.store(message.negative_current);
    }>(config::k_bms_can_id, 9);
    hal::can::listen<bms::MasterSummaryMessage, [](const bms::MasterSummaryMessage &message) {
        min_cell_voltage.store(message.min_voltage);
        max_cell_voltage.store(message.max_voltage);
        min_cell_temperature.store(message.min_temperature);
        max_cell_temperature.store(message.max_temperature);
    }>(config::k_bms_can_id, 10);

    // Per-segment BMS data, forwarded over the radio. These take the last three filters.
    for (auto &segment : s_segments) {
        segment.cell_voltages.fill(std::numeric_limits<std::uint16_t>::max());
        segment.temperatures.fill(std::numeric_limits<std::int8_t>::min());
    }
    hal::can::listen<bms::SegmentSummaryMessage, [](const bms::SegmentSummaryMessage &message) {
        if (message.segment_id < s_segments.size()) {
            auto &segment = s_segments[message.segment_id];
            segment.error_flags = message.segment_flags;
            segment.degraded_bitset = message.degraded_bitset;
            segment.balance_bitset = message.balance_bitset;
            segment.max_correction = message.max_correction;
        }
    }>(config::k_bms_can_id, 11);
    hal::can::listen<bms::SegmentVoltageMessage, [](const bms::SegmentVoltageMessage &message) {
        const auto offset = std::size_t{message.group_id} * message.voltages.size();
        if (message.segment_id < s_segments.size() && offset + message.voltages.size() <= k_bms_cell_count) {
            auto &cell_voltages = s_segments[message.segment_id].cell_voltages;
            for (std::size_t i = 0; i < message.voltages.size(); i++) {
                cell_voltages[offset + i] = message.voltages[i];
            }
        }
    }>(config::k_bms_can_id, 12);
    hal::can::listen<bms::SegmentTemperatureMessage, [](const bms::SegmentTemperatureMessage &message) {
        const auto offset = std::size_t{message.group_id} * message.temperatures.size();
        if (message.segment_id < s_segments.size() && offset + message.temperatures.size() <= k_bms_temperature_count) {
            auto &temperatures = s_segments[message.segment_id].temperatures;
            for (std::size_t i = 0; i < message.temperatures.size(); i++) {
                temperatures[offset + i] = message.temperatures[i];
            }
        }
    }>(config::k_bms_can_id, 13);

    // Initialise ADC to sample all LVS inputs.
    std::array<volatile std::uint16_t, 10> adc_buffer{};
    hal::adc_init(ADC1, adc_buffer.size());
    for (std::uint32_t i = 0; i < adc_buffer.size(); i++) {
        hal::adc_sequence_channel(ADC1, i + 1, i, 0b010u);
    }
    hal::adc_init_dma(adc_buffer);
    DMA1_Channel1->CCR |= DMA_CCR_TCIE;

    // Configure expander I2C pins for peripheral use and initialise the state machine.
    hal::gpio::configure(k_scl, hal::gpio::OutputMode::AlternateOpenDrain, hal::gpio::SlewRate::_2M);
    hal::gpio::configure(k_sda, hal::gpio::OutputMode::AlternateOpenDrain, hal::gpio::SlewRate::_2M);
    s_i2c_sm.init();

    // Configure the DTI_OK and brake switch sample pins which are not on the expander.
    hal::gpio::configure(k_dti_ok_sample, hal::gpio::InputMode::Floating);
    hal::gpio::configure(k_brake_switch, hal::gpio::InputMode::Floating);

    // Enable CAN, ADC, and I2C IRQs.
    hal::irq_enable(CAN1_SCE_IRQn, 5);
    hal::irq_enable(CAN1_TX_IRQn, 6);
    hal::irq_enable(CAN1_RX0_IRQn, 7);
    hal::irq_enable(DMA1_Channel1_IRQn, 8);
    hal::irq_enable(I2C1_EV_IRQn, 9);
    hal::irq_enable(I2C1_ER_IRQn, 9);

    // Configure the expander pins.
    expander_write(ExpanderRegister::OutputPort0, 0);
    expander_write(ExpanderRegister::OutputPort1, 0);
    expander_write(ExpanderRegister::PolarityPort0, 0);
    expander_write(ExpanderRegister::PolarityPort1, 0);
    expander_write(ExpanderRegister::ConfigurationPort0, 0xff);
    expander_write(ExpanderRegister::ConfigurationPort1, 0xee);

    // Keep track of when any TS prevention flag is first seen so that a debounce period can be implemented.
    std::optional<TickType_t> ts_prevention_flag_time;

    // Keep track of when the BMS OK sample was first seen low so that it can be debounced, and when the BMS last
    // reported serious and noise-prone faults.
    std::optional<TickType_t> bms_ok_low_time;
    std::optional<TickType_t> bms_serious_fault_time;
    std::optional<TickType_t> bms_noise_fault_time;

    // Keep track of whether TS activation is currently allowed. The grace period only applies once it has been allowed.
    // This prevents TS from being activated if any flags are currently set.
    bool ts_allowed = false;

    // Keep track of whether the ready-to-drive state has been latched on. This is needed because, whilst most of the
    // RTD prevention flags are continuously checked, some, like the brake being pressed are only needed for initial
    // activation.
    bool rtd_latched = false;

    // The throttle actually sent to the inverter, which is ramped up towards the desired throttle at low speed.
    std::uint16_t ramped_throttle = 0;

    freertos::PeriodScheduler scheduler;
    while (true) {
        scheduler.delay_until_ms(k_control_period);

        // Sample all ADC channels.
        hal::adc_start(ADC1);
        freertos::notify_take(0, true, portMAX_DELAY);

        // Retrieve expiry tracked data.
        const auto front_status = front_status_tracked.get();
        const auto front_throttle = front_throttle_tracked.get();
        const auto precharge_status = precharge_status_tracked.get();
        const auto inverter_gd3 = inverter_gd3_tracked.get();
        const auto bms_status = bms_status_tracked.get();

        // Build a bitset of component online states.
        OnlineFlags online_flags;
        if (front_status) {
            online_flags.set(OnlineFlag::FrontOnline);
        }
        if (precharge_status) {
            online_flags.set(OnlineFlag::PrechargeOnline);
        }
        if (inverter_gd3) {
            online_flags.set(OnlineFlag::InverterOnline);
        }
        if (bms_status) {
            online_flags.set(OnlineFlag::BmsOnline);
        }

        // Create an array of rear and front measured fuse voltages. The sampling inputs have a 5.7x divider on them.
        std::array<std::uint16_t, 17> fuse_voltages{};
        std::transform(adc_buffer.begin(), adc_buffer.end(), fuse_voltages.begin(), [](std::uint16_t adc_value) {
            return (((k_mcu_vref * adc_value) >> 12) * 57) / 10;
        });
        if (front_status) {
            freertos::in_critical_section([&] {
                auto out_it = std::next(fuse_voltages.begin(), 10);
                std::copy(front_lvs_voltages.begin(), front_lvs_voltages.end(), out_it);
            });
        }

        // Rate fuse soundness based on the highest voltage we measure.
        std::uint16_t lvs_min_voltage = std::numeric_limits<std::uint16_t>::max();
        const auto lvs_max_voltage = *std::max_element(fuse_voltages.begin(), fuse_voltages.end());
        FuseBitset fuse_bitset;
        for (std::uint16_t fuse = 0; fuse < fuse_voltages.size(); fuse++) {
            if (lvs_max_voltage - fuse_voltages[fuse] <= k_fuse_threshold) {
                // The fuse is deemed working.
                fuse_bitset.set(Fuse(fuse));
                lvs_min_voltage = std::min(lvs_min_voltage, fuse_voltages[fuse]);
            }
        }

        // Sample rear-local shutdown pins.
        const auto expander_port_0 = expander_read(ExpanderRegister::InputPort0).value_or(0);
        const auto expander_port_1 = expander_read(ExpanderRegister::InputPort1).value_or(0);
        auto rear_shutdown_samples = static_cast<RearShutdownSamples>(expander_port_0);
        if ((expander_port_1 & (1u << 2)) != 0) {
            rear_shutdown_samples.set(RearShutdownSample::BmsOk);
        }
        if ((expander_port_1 & (1u << 3)) != 0) {
            rear_shutdown_samples.set(RearShutdownSample::ImdOk);
        }
        if (hal::gpio::read(k_dti_ok_sample)) {
            rear_shutdown_samples.set(RearShutdownSample::DtiOk);
        }

        // Classify the BMS' currently reported faults as serious or noise-prone. See the BMS OK handling comment at the
        // top of the file.
        const auto now = xTaskGetTickCount();
        bool bms_serious_fault = false;
        bool bms_noise_fault = false;
        if (bms_status) {
            auto serious_master_flags = bms_status->master_flags;
            serious_master_flags.clear(bms::MasterError::SegmentError);
            bms_serious_fault |= serious_master_flags.any_set();
            bms_noise_fault |= bms_status->master_flags.is_set(bms::MasterError::SegmentError);
        }
        freertos::in_critical_section([&] {
            for (const auto &segment : s_segments) {
                auto serious_segment_flags = segment.error_flags;
                serious_segment_flags.clear(bms::SegmentError::Disconnected);
                serious_segment_flags.clear_all(k_bms_noise_segment_errors);
                bms_serious_fault |= serious_segment_flags.any_set();
                bms_noise_fault |= (segment.error_flags.value() & k_bms_noise_segment_errors.value()) != 0;
            }
        });
        if (bms_serious_fault) {
            bms_serious_fault_time.emplace(now);
        }
        if (bms_noise_fault) {
            bms_noise_fault_time.emplace(now);
        }
        const bool bms_serious_fault_recent =
            bms_serious_fault_time && now - *bms_serious_fault_time < pdMS_TO_TICKS(k_bms_fault_memory);
        const bool bms_noise_fault_recent =
            bms_noise_fault_time && now - *bms_noise_fault_time < pdMS_TO_TICKS(k_bms_fault_memory);

        // Decide whether to ignore BMS OK being low. If ignored, mask it as OK so that it neither prevents TS nor hides
        // any downstream shutdown open cause, but still report it in telemetry. A serious fault or the BMS being
        // offline is always acted on.
        if (rear_shutdown_samples.is_set(RearShutdownSample::BmsOk)) {
            bms_ok_low_time.reset();
        } else {
            if (!bms_ok_low_time) {
                bms_ok_low_time.emplace(now);
            }
            bool ignore_bms_ok_low = false;
            if (bms_status && !bms_serious_fault_recent) {
                ignore_bms_ok_low = bms_noise_fault_recent || now - *bms_ok_low_time < pdMS_TO_TICKS(k_bms_ok_low_delay);
            }
            if (ignore_bms_ok_low) {
                rear_shutdown_samples.set(RearShutdownSample::BmsOk);
                s_shutdown_causes_seen.fetch_or(1u << util::to_underlying(ShutdownCircuitOpenCause::BmsLatch));
            }
        }

        // Compute a cause for the shutdown circuit being open.
        const auto shutdown_open_cause = compute_shutdown_open_cause(front_status, rear_shutdown_samples);

        // Compute TS activation prevention flags.
        TsPreventionFlags ts_prevention_flags;
        if (shutdown_open_cause != ShutdownCircuitOpenCause::None) {
            ts_prevention_flags.set(TsPreventionFlag::ShutdownOpen);
        }
        // if (fuse_bitset.set_count() != fuse_voltages.size()) {
        //     ts_prevention_flags.set(TsPreventionFlag::BadFuse);
        // }
        if (online_flags.is_clear(OnlineFlag::FrontOnline)) {
            ts_prevention_flags.set(TsPreventionFlag::FrontOffline);
        }
        if (front_status && !front_status->ts_activation_desired) {
            ts_prevention_flags.set(TsPreventionFlag::NotRequested);
        }
        if (online_flags.is_clear(OnlineFlag::PrechargeOnline)) {
            ts_prevention_flags.set(TsPreventionFlag::PrechargeOffline);
        }
        if (precharge_status && !is_precharge_state_good(precharge_status->state)) {
            ts_prevention_flags.set(TsPreventionFlag::PrechargeState);
        }
        if (online_flags.is_clear(OnlineFlag::InverterOnline)) {
            ts_prevention_flags.set(TsPreventionFlag::InverterOffline);
        }
        if (inverter_gd3 && !is_inverter_fault_good(inverter_gd3->fault_code)) {
            ts_prevention_flags.set(TsPreventionFlag::InverterFault);
        }
        if (online_flags.is_clear(OnlineFlag::BmsOnline)) {
            ts_prevention_flags.set(TsPreventionFlag::BmsOffline);
        }
        // if (bms_status && bms_status->master_flags.any_set()) {
        //     ts_prevention_flags.set(TsPreventionFlag::BmsFault);
        // }

        // Accumulate everything seen this cycle for the next telemetry frame. The TS flags are taken before the grace
        // period below clears them, so transients that are ridden out still show up in telemetry.
        s_ts_prevention_seen.fetch_or(ts_prevention_flags.value());
        if (shutdown_open_cause != ShutdownCircuitOpenCause::None) {
            s_shutdown_causes_seen.fetch_or(1u << util::to_underlying(shutdown_open_cause));
        }
        const FuseBitset::type_t all_fuses_mask = (1u << fuse_voltages.size()) - 1u;
        s_blown_fuses_seen.fetch_or(~fuse_bitset.value() & all_fuses_mask);

        // Keep track of first set flag time.
        if (ts_prevention_flags.none_set()) {
            ts_prevention_flag_time.reset();
        } else if (!ts_prevention_flag_time) {
            ts_prevention_flag_time.emplace(xTaskGetTickCount());
        }

        // Hold TS activation latched unless it has not been allowed yet, it is no longer requested, or the grace period
        // has expired. Activation requires no flags to be set. Alter the flags so that the latched flags get broadcast.
        // Also exempt the PrechargeState flag as, if it's present, TS has already been deactivated by the precharge
        // anyway, so we should cut inverter power ASAP. In the same vein, ShutdownOpen could be excluded however we
        // want to ignore any noise on the shutdown circuit measurements.
        bool should_prevent_ts_activation = false;
        should_prevent_ts_activation |= !ts_allowed && ts_prevention_flags.any_set();
        should_prevent_ts_activation |= ts_prevention_flag_time && xTaskGetTickCount() - *ts_prevention_flag_time >=
                                                                       pdMS_TO_TICKS(k_prevention_grace_period);
        should_prevent_ts_activation |= ts_prevention_flags.is_set(TsPreventionFlag::NotRequested);
        should_prevent_ts_activation |= ts_prevention_flags.is_set(TsPreventionFlag::PrechargeState);
        if (!should_prevent_ts_activation) {
            ts_prevention_flags = TsPreventionFlags();
        }
        ts_allowed = !should_prevent_ts_activation;

        // Compute RTD prevention flags.
        RtdPreventionFlags rtd_prevention_flags;
        if (ts_prevention_flags.any_set()) {
            rtd_prevention_flags.set(RtdPreventionFlag::TsNotActive);
        }
        if (precharge_status && precharge_status->state != precharge::State::Active) {
            rtd_prevention_flags.set(RtdPreventionFlag::TsNotActive);
        }
        if (front_status && !front_status->rtd_activation_desired) {
            rtd_prevention_flags.set(RtdPreventionFlag::NotRequested);
        }
        if (front_status && !front_status->apps_calibrated) {
            rtd_prevention_flags.set(RtdPreventionFlag::AppsNotCalibrated);
        }
        rtd_latched &= rtd_prevention_flags.none_set();

        // Brake switch RTD flag is latched since it's only required when activating RTD.
        const bool brake_pressed = hal::gpio::read(k_brake_switch);
        if (!rtd_latched) {
            if (!brake_pressed) {
                rtd_prevention_flags.set(RtdPreventionFlag::BrakeNotPressed);
            }
            if (!front_status) {
                rtd_prevention_flags.set(RtdPreventionFlag::NotRequested);
            }
            if (!precharge_status) {
                rtd_prevention_flags.set(RtdPreventionFlag::TsNotActive);
            }
        }

        // Latch RTD active if no prevention flags set.
        if (rtd_prevention_flags.none_set()) {
            rtd_latched = true;
        }
        s_rtd_prevention_seen.fetch_or(rtd_prevention_flags.value());

        // Allow a 20 amp max brake current so the motor can hold torque against the driveline springing back at low
        // speed, and some energy can flow back when the motor slows down. This is 4 A per cell across the 5p pack,
        // below the P45B's 4.5 A standard charge current. There is no proper regen support for now.
        dti::SetMaxBrakeDirectCurrentMessage set_max_charge{
            .current = 200,
        };
        hal::can::transmit(config::k_dti_can_id, set_max_charge);

        // Cut all power to the inverter if any flags are present preventing TS activation. If this happens, the
        // precharge allows an approximately 250 ms window for the heartbeat to expire before opening the AIRs. That
        // gives us a window to cut power smoothly before it's abruptly removed from the inverter.
        if (ts_prevention_flags.any_set()) {
            dti::SetMaxDirectCurrentMessage set_max_discharge{
                .current = 0,
            };
            hal::can::transmit(config::k_dti_can_id, set_max_discharge);
        } else {
            // Good to set 200 amp discharge limit. This must stay below the BMS overcurrent threshold.
            // TODO: Get this from the BMS.
            dti::SetMaxDirectCurrentMessage set_max_discharge{
                .current = 2000,
            };
            hal::can::transmit(config::k_dti_can_id, set_max_discharge);

            // Send precharge heatbeat.
            hal::can::transmit(config::k_precharge_can_id, precharge::HeartbeatMessage{});
        }

        // Always send a throttle to the inverter to avoid it coasting. If RTD flags are present (including if TS is
        // off), we send zero absolute current. If the brake is pressed, we avoid powering the motor briefly.
        if (rtd_latched && front_throttle && !brake_pressed) {
            // Apply a current preload at low motor RPM. The front handles deadzone so a non-zero desired throttle
            // indicates the driver wants to move.
            auto desired_throttle = front_throttle->desired_throttle;
            if (desired_throttle > 0) {
                desired_throttle = std::max<std::uint16_t>(desired_throttle, preload_floor(motor_erpm.load()));
            }

            // Ramp increases in throttle in at low speed to avoid winding up the driveline.
            const auto erpm = motor_erpm.load();
            const bool low_speed = erpm > -k_low_speed_ramp_erpm && erpm < k_low_speed_ramp_erpm;
            if (low_speed && desired_throttle > ramped_throttle) {
                ramped_throttle = std::min<std::uint16_t>(desired_throttle, ramped_throttle + k_low_speed_ramp_step);
            } else {
                ramped_throttle = desired_throttle;
            }

            dti::SetRelativeCurrentMessage set_relative_current{
                .percentage = util::clamp(static_cast<std::int16_t>(ramped_throttle), 0, 1000),
            };
            hal::can::transmit(config::k_dti_can_id, set_relative_current);
        } else {
            ramped_throttle = 0;
            dti::SetCurrentMessage set_current{
                .current = 0,
            };
            hal::can::transmit(config::k_dti_can_id, set_current);
        }

        // Broadcast status message.
        if (scheduler.ticks() % (config::k_status_period / k_control_period) == 0) {
            StatusMessage status_message{
                .shutdown_open_cause = shutdown_open_cause,
                .ts_prevention_flags = ts_prevention_flags,
                .rtd_prevention_flags = rtd_prevention_flags,
            };
            hal::can::transmit(config::k_rear_can_id, status_message);
        }

        // Write to GPIO expander outputs.
        std::uint8_t expander_out = 0;
        if (precharge_status && precharge_status->state == precharge::State::Active) {
            // Run the coolant pump whilst the TS is active.
            expander_out |= 1u << 0;
        }
        if (brake_pressed) {
            expander_out |= 1u << 4;
        }
        expander_write(ExpanderRegister::OutputPort1, expander_out);

        // Update radio data.
        s_radio_data.overwrite(RadioData{
            .online_flags = online_flags,
            .fuse_bitset = fuse_bitset,
            .lvs_min_voltage = lvs_min_voltage,
            .lvs_max_voltage = lvs_max_voltage,
            .shutdown_open_cause = shutdown_open_cause,
            .ts_prevention_flags = ts_prevention_flags,
            .rtd_prevention_flags = rtd_prevention_flags,
            .inverter_input_voltage = inverter_input_voltage,
            .motor_current = motor_current,
            .motor_erpm = motor_erpm,
            .inverter_gd3 = inverter_gd3,
            .front_throttle = front_throttle,
            .precharge_status = precharge_status,
            .bms_status = bms_status,
            .positive_current = positive_current,
            .negative_current = negative_current,
            .min_cell_voltage = min_cell_voltage,
            .max_cell_voltage = max_cell_voltage,
            .min_cell_temperature = min_cell_temperature,
            .max_cell_temperature = max_cell_temperature,
            .brake_pressed = brake_pressed,
        });
    }
}

void radio_task(void *) {
    // Delay to allow the radio to leave its bootloader.
    vTaskDelay(pdMS_TO_TICKS(50));

    // Configure GPIOs.
    hal::gpio::configure(k_radio_tx, hal::gpio::OutputMode::AlternatePushPull, hal::gpio::SlewRate::_10M);
    hal::gpio::configure(k_radio_rx, hal::gpio::InputMode::Floating);
    hal::gpio::configure(k_radio_cts, hal::gpio::InputMode::Floating);
    hal::gpio::configure(k_radio_rts, hal::gpio::InputMode::PullDown);

    // Enable peripheral clocks.
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    // Configure DMA with the transfer complete interrupt enabled.
    std::array<std::uint8_t, 256> tx_bytes;
    DMA1_Channel4->CPAR = std::bit_cast<std::uint32_t>(&USART1->DR);
    DMA1_Channel4->CMAR = std::bit_cast<std::uint32_t>(tx_bytes.data());
    DMA1_Channel4->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE;

    // Program the configured baud rate.
    USART1->BRR = 56000000 / k_radio_baud;

    // Enable UART with DMA and transmission enabled.
    USART1->CR3 = USART_CR3_DMAT;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;

    // Enable the interrupt.
    hal::irq_enable(DMA1_Channel4_IRQn, 7);

    // Keep track of the number of transmission windows we've missed.
    std::uint8_t missed_tx_count = 0;

    // The BMS segment whose full readings went in the last frame.
    std::size_t radio_segment = 0;

    // Keep track of latest valid messages received.
    front::ThrottleMessage front_throttle{};
    dti::GeneralData3 inverter_gd3{};
    precharge::StatusMessage precharge_status{};
    bms::MasterStatusMessage bms_status{};

    freertos::PeriodScheduler scheduler;
    while (true) {
        scheduler.delay_until_ms(k_radio_period);

        // Don't transmit if the radio's UART buffer is near full.
        if (hal::gpio::read(k_radio_cts)) {
            missed_tx_count++;
            continue;
        }

        const auto data = *s_radio_data.receive(portMAX_DELAY);
        if (data.front_throttle) {
            front_throttle = *data.front_throttle;
        }
        if (data.inverter_gd3) {
            inverter_gd3 = *data.inverter_gd3;
        }
        if (data.precharge_status) {
            precharge_status = *data.precharge_status;
        }
        if (data.bms_status) {
            bms_status = *data.bms_status;
        }

        // Build a telemetry frame with the data offset by one byte to allow for the first COBS code. The size is also
        // limited to 3 bytes fewer to allow for the overall COBS overhead.
        util::Stream stream(std::span<std::uint8_t>(tx_bytes).subspan(1, 253));

        // Append general information.
        stream.write_be(freertos::uptime_ms());
        stream.write_byte(missed_tx_count);

        // Append online status bitset for each component.
        stream.write_be(data.online_flags.value());

        // Append distribution information.
        stream.write_be(data.fuse_bitset.value());
        stream.write_be(data.lvs_min_voltage);
        stream.write_be(data.lvs_max_voltage);
        stream.write_be(util::to_underlying(data.shutdown_open_cause));
        stream.write_be(data.ts_prevention_flags.value());
        stream.write_be(data.rtd_prevention_flags.value());

        // Append powertrain information.
        stream.write_be(util::to_underlying(inverter_gd3.fault_code));
        stream.write_be(inverter_gd3.controller_temperature);
        stream.write_be(inverter_gd3.motor_temperature);
        stream.write_be(data.inverter_input_voltage);
        stream.write_be(data.motor_current);
        stream.write_be(data.motor_erpm);

        // Append APPS information.
        stream.write_be(front_throttle.desired_throttle);
        stream.write_be(front_throttle.pedal_travel);

        // Append precharge information.
        stream.write_be(util::to_underlying(precharge_status.state));
        stream.write_be(precharge_status.error_flags.value());
        stream.write_be(precharge_status.precharge_voltage);
        stream.write_be(precharge_status.tractive_voltage);
        stream.write_be(precharge_status.relay_states.value());

        // Append BMS information.
        stream.write_be(bms_status.master_flags.value());
        stream.write_be(bms_status.i2c_error_count);
        stream.write_be(data.positive_current);
        stream.write_be(data.negative_current);
        stream.write_be(data.min_cell_voltage);
        stream.write_be(data.max_cell_voltage);
        stream.write_be(data.min_cell_temperature);
        stream.write_be(data.max_cell_temperature);

        // Append everything seen since the previous frame, including flags which were set and cleared in between.
        stream.write_be(s_ts_prevention_seen.exchange(0));
        stream.write_be(s_rtd_prevention_seen.exchange(0));
        stream.write_be(s_shutdown_causes_seen.exchange(0));
        stream.write_be(s_blown_fuses_seen.exchange(0));
        stream.write_be(s_expander_error_count.load());

        // Append brake switch state.
        stream.write_byte(data.brake_pressed ? 1 : 0);

        // Append every BMS segment's error flags, then one segment's full readings. Only connected segments are sent,
        // in turn, so each one refreshes about every 0.6 s with six fitted.
        std::array<bms::SegmentErrorFlags, k_bms_segment_count> segment_flags;
        SegmentReadings segment;
        freertos::in_critical_section([&] {
            for (std::size_t i = 0; i < s_segments.size(); i++) {
                segment_flags[i] = s_segments[i].error_flags;
            }
            for (std::size_t i = 0; i < s_segments.size(); i++) {
                radio_segment = (radio_segment + 1) % s_segments.size();
                if (segment_flags[radio_segment].is_clear(bms::SegmentError::Disconnected)) {
                    break;
                }
            }
            segment = s_segments[radio_segment];
        });
        for (const auto flags : segment_flags) {
            stream.write_be(flags.value());
        }
        stream.write_byte(static_cast<std::uint8_t>(radio_segment));
        stream.write_be(segment.degraded_bitset);
        stream.write_be(segment.balance_bitset);
        stream.write_be(segment.max_correction);
        for (const auto voltage : segment.cell_voltages) {
            stream.write_be(voltage);
        }
        for (const auto temperature : segment.temperatures) {
            stream.write_be(temperature);
        }

        // Append a checksum.
        stream.write_be(freertos::in_critical_section([&] {
            return hal::crc_compute(stream.bytes());
        }));

        // COBS encode the data array in place.
        std::uint32_t write_index = 1;
        std::uint32_t code_index = 0;
        tx_bytes[code_index] = 1;
        for (std::uint32_t i = 1; i <= stream.head(); i++) {
            const std::uint8_t byte = tx_bytes[i];
            if (byte != 0) {
                tx_bytes[write_index++] = byte;
                tx_bytes[code_index]++;
            } else {
                code_index = write_index++;
                tx_bytes[code_index] = 1;
            }
        }

        // Append the frame delimiter.
        tx_bytes[write_index++] = 0;

        // Start the DMA transfer.
        USART1->SR = 0;
        DMA1_Channel4->CNDTR = write_index;
        DMA1_Channel4->CCR |= DMA_CCR_EN;
    }
}

void swd_task(void *) {
    freertos::PeriodScheduler scheduler;
    while (true) {
        scheduler.delay_until_ms(1000);
        hal::swd_printf("--------------------------------\n");
        hal::swd_printf("Uptime: %u\n", freertos::uptime_ms() / 1000);

        const auto can_stats = hal::can::get_stats();
        hal::swd_printf("CAN status: %s %u/%u %u/%u\n", hal::can::is_online() ? "online" : "offline",
                        can_stats.rx_count, can_stats.lost_rx_count, can_stats.tx_count, can_stats.lost_tx_count);
    }
}

} // namespace

extern "C" void DMA1_Channel1_IRQHandler() {
    freertos::InterruptYielder interrupt_yielder;
    DMA1->IFCR = DMA_IFCR_CTCIF1;
    s_control_task.notify_give_isr(0, interrupt_yielder);
}

extern "C" void DMA1_Channel4_IRQHandler() {
    // Clear the pending flag and disable the channel.
    DMA1->IFCR = DMA_IFCR_CTCIF4;
    DMA1_Channel4->CCR &= ~DMA_CCR_EN;
}

extern "C" void I2C1_EV_IRQHandler() {
    freertos::InterruptYielder interrupt_yielder;
    if (!s_i2c_sm.event()) {
        // State not changed.
        return;
    }

    const auto state = s_i2c_sm.state();
    if (state == i2c::State::Idle || state == i2c::State::NoAck || state == i2c::State::Error) {
        // Signal transaction completion.
        s_control_task.notify_give_isr(1, interrupt_yielder);
    }
}

extern "C" void I2C1_ER_IRQHandler() {
    freertos::InterruptYielder interrupt_yielder;
    s_i2c_sm.error();
    s_control_task.notify_give_isr(1, interrupt_yielder);
}

void vApplicationIdleHook() {
    hal::enter_sleep_mode(hal::WakeupSource::Interrupt);
}

void app_main() {
    s_radio_data.init();
    s_control_task.init(&control_task, "main", 3);
    s_radio_task.init(&radio_task, "radio", 1);
    if constexpr (config::enable_debug_logs()) {
        s_swd_task.init(&swd_task, "swd", 0);
    }
    vTaskStartScheduler();
}
