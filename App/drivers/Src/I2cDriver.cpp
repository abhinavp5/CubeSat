#include "I2cDriver.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <bitset>
#include <stdint.h>
namespace {

// Per-instance hardware that differs between I2C1..I2C4. RX DMA uses
// DMA1 channel N for I2C N; keep those channels free elsewhere.
struct i2c_hw {
  uint32_t dma_request;
  DMA_Channel_TypeDef *dma_channel;
  IRQn_Type ev_irq;
  IRQn_Type er_irq;
  IRQn_Type dma_irq;
};

// Most urgent NVIC priority that may still call FreeRTOS FromISR functions
constexpr uint32_t kIrqPriority = configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY;

const std::array<i2c_hw, I2C_INSTANCE_LEN> i2c_hw_list{{
    {DMA_REQUEST_I2C1_RX, DMA1_Channel1, I2C1_EV_IRQn, I2C1_ER_IRQn,
     DMA1_Channel1_IRQn},
    {DMA_REQUEST_I2C2_RX, DMA1_Channel2, I2C2_EV_IRQn, I2C2_ER_IRQn,
     DMA1_Channel2_IRQn},
    {DMA_REQUEST_I2C3_RX, DMA1_Channel3, I2C3_EV_IRQn, I2C3_ER_IRQn,
     DMA1_Channel3_IRQn},
    {DMA_REQUEST_I2C4_RX, DMA1_Channel4, I2C4_EV_IRQn, I2C4_ER_IRQn,
     DMA1_Channel4_IRQn},
}};

} // namespace

// Imported CubeMX code, Platform/STM32G474VET3/Src/i2c.c
extern "C" {
I2C_HandleTypeDef *I2C_init(I2C_TypeDef *inst, uint32_t baudrate);
void HAL_I2C_MspInit_custom(I2C_TypeDef *inst, Pin pin, uint8_t af);
uint32_t compute_timing(uint32_t baudrate);
}

extern "C" {
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
  // get the instance from the object
  I2C *handle = I2C::handle(hi2c);
  if (handle) {

    handle->isr_internal_callback();
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
  I2C *handle = I2C::handle(hi2c);
  if (handle) {
    handle->isr_error_callback();
  }
}

/* Vector table entries (weak Default_Handler in the startup file) */
void I2C1_EV_IRQHandler(void) { I2C::irq_event(0); }
void I2C1_ER_IRQHandler(void) { I2C::irq_error(0); }
void I2C2_EV_IRQHandler(void) { I2C::irq_event(1); }
void I2C2_ER_IRQHandler(void) { I2C::irq_error(1); }
void I2C3_EV_IRQHandler(void) { I2C::irq_event(2); }
void I2C3_ER_IRQHandler(void) { I2C::irq_error(2); }
void I2C4_EV_IRQHandler(void) { I2C::irq_event(3); }
void I2C4_ER_IRQHandler(void) { I2C::irq_error(3); }
void DMA1_Channel1_IRQHandler(void) { I2C::irq_dma(0); }
void DMA1_Channel2_IRQHandler(void) { I2C::irq_dma(1); }
void DMA1_Channel3_IRQHandler(void) { I2C::irq_dma(2); }
void DMA1_Channel4_IRQHandler(void) { I2C::irq_dma(3); }
}
I2C::I2C(Pin SDA, Pin SCL) : sda_{SDA}, scl_{SCL} {
  if (_validate_i2c_pins()) {
    initialized_ = true;
  }
  // If it reaches here than not a valid configurations
}

bool I2C::init(uint32_t baudrate) {
  if (!initialized_) {
    return false; // invalid pins or peripheral already claimed
  }
  if (hw_ready_) {
    return true;
  }
  // compute_timing() returns 0 for unsupported speeds, and its values are only
  // right for a 16 MHz kernel clock; either would run the bus at the wrong
  // speed
  if (compute_timing(baudrate) == 0 ||
      HAL_RCC_GetPCLK1Freq() != TIMING_CLOCK_HZ) {
    return false;
  }
  const i2c_hw &hw = i2c_hw_list[index_];

  // The imported MspInit only enables the ports of CubeMX's original pins
  enable_port_clock(sda_.block);
  enable_port_clock(scl_.block);
  HAL_I2C_MspInit_custom(peripheral_.i2c_handle, sda_, sda_af_);
  HAL_I2C_MspInit_custom(peripheral_.i2c_handle, scl_, scl_af_);

  // The imported MX_I2Cx_Init swallows HAL errors, so check the handle state
  hal_ = I2C_init(peripheral_.i2c_handle, baudrate);
  if (hal_ == nullptr || hal_->State != HAL_I2C_STATE_READY) {
    return false;
  }
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  // RX DMA channel, one byte per request into the frame buffer
  hdma_rx_.Instance = hw.dma_channel;
  hdma_rx_.Init.Request = hw.dma_request;
  hdma_rx_.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_rx_.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_rx_.Init.MemInc = DMA_MINC_ENABLE;
  hdma_rx_.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_rx_.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_rx_.Init.Mode = DMA_NORMAL;
  hdma_rx_.Init.Priority = DMA_PRIORITY_LOW;
  if (HAL_DMA_Init(&hdma_rx_) != HAL_OK) {
    return false;
  }
  __HAL_LINKDMA(hal_, hdmarx, hdma_rx_);

  // Interrupts
  HAL_NVIC_SetPriority(hw.ev_irq, kIrqPriority, 0);
  HAL_NVIC_EnableIRQ(hw.ev_irq);
  HAL_NVIC_SetPriority(hw.er_irq, kIrqPriority, 0);
  HAL_NVIC_EnableIRQ(hw.er_irq);
  HAL_NVIC_SetPriority(hw.dma_irq, kIrqPriority, 0);
  HAL_NVIC_EnableIRQ(hw.dma_irq);

  hw_ready_ = true;
  return true;
}

bool I2C::write(uint8_t slave_address, uint8_t *tx_data, uint16_t data_len) {
  if (!hw_ready_ || slave_address > 0x7f) {
    return false;
  }

  return polled_ok(HAL_I2C_Master_Transmit(hal_, (slave_address << 1), tx_data,
                                           data_len, timeoutMS));
}

bool I2C::read(uint8_t slave_address, uint8_t *rx_data, uint16_t data_len) {
  if (!hw_ready_ || slave_address > 0x7f) {
    return false;
  }

  return polled_ok(HAL_I2C_Master_Receive(hal_, (slave_address << 1), rx_data,
                                          data_len, timeoutMS));
}

// A timed-out transfer leaves the peripheral BUSY and every later call fails
// (INA226 read 0 mV for good after one image save). PE off/on is the G4's
// software reset of the I2C state machine and flags.
bool I2C::polled_ok(HAL_StatusTypeDef status) {
  if (status != HAL_OK) {
    __HAL_I2C_DISABLE(hal_);
    __HAL_I2C_ENABLE(hal_);
  }
  return status == HAL_OK;
}

bool I2C::start_transfer(uint8_t slave_address, uint16_t reg,
                         uint8_t *payload_storage, uint8_t frame_size) {

  if (!hw_ready_ || streaming_ ||
      HAL_I2C_GetState(hal_) != HAL_I2C_STATE_READY || !payload_storage ||
      frame_size == 0 || slave_address > 0x7F || reg > 0xFF) {
    return false;
  }
  dev_address_ = slave_address;
  mem_address_ = reg;
  frame_size_ = frame_size;
  buf_[0] = payload_storage;
  buf_[1] = payload_storage + frame_size;
  dma_idx_ = 0;
  pending_.store(false, std::memory_order_relaxed);
  consumer_ = xTaskGetCurrentTaskHandle();
  if (consumer_ == nullptr) {
    return false;
  }

  // HAL quirk: an I2C error during the register-address phase of a DMA read
  // leaves the RX DMA channel armed and BUSY (HAL only aborts it once the data
  // phase has started), and every later read then fails with
  // HAL_I2C_ERROR_DMA. Clear it so a restart after an error works.
  if (hdma_rx_.State != HAL_DMA_STATE_READY) {
    HAL_DMA_Abort(&hdma_rx_);
  }

  streaming_ = true;
  if (!_arm_next()) {
    streaming_ = false;
    return false;
  }
  return true;
}

bool I2C::_arm_next() {
  return HAL_I2C_Mem_Read_DMA(hal_, dev_address_ << 1, mem_address_,
                              I2C_MEMADD_SIZE_8BIT, buf_[dma_idx_],
                              frame_size_) == HAL_OK;
}
void I2C::stop_transfer() {
  // Reset State
  streaming_ = false;
  HAL_I2C_Master_Abort_IT(hal_, dev_address_ << 1);
}

bool I2C::_validate_i2c_pins() {
  // Both pins must be free: not reserved by the board or owned by a driver
  if (sda_.id == scl_.id || !pin_is_available(sda_) ||
      !pin_is_available(scl_)) {
    return false;
  }
  uint8_t idx = 0;
  for (const valid_i2c_configs &p : i2c_peripheral_list) {
    int sda_af = find_af(p.SDA, sda_);
    int scl_af = find_af(p.SCL, scl_);
    if (sda_af >= 0 && scl_af >= 0 && !occupied_map_[idx]) {
      occupied_map_[idx] = true;
      claim_pin(sda_);
      claim_pin(scl_);
      // Assign the Peripheral
      index_ = idx;
      sda_af_ = static_cast<uint8_t>(sda_af);
      scl_af_ = static_cast<uint8_t>(scl_af);
      peripheral_.i2c_handle = p.handle();
      peripheral_.SDA = sda_;
      peripheral_.SCL = scl_;

      // Add to the instance registry
      instance_registry_[idx] = this;
      return true;
    }
    ++idx;
  }
  return false;
}

void I2C::isr_internal_callback() {
  // Slot that just finished filling
  uint32_t filled = dma_idx_;
  bool notify = false;

  if (pending_.load(std::memory_order_acquire)) {
    // if this is true the consumer still holds the thread
    overruns_++;
  } else {
    dma_idx_ ^= 1;
    pending_.store(true, std::memory_order_relaxed); // Ensure that the consudmr
                                                     // does not read from here
    notify = true;
  }

  // Start filling the next slot. If that fails the stream has stopped, so
  // tell the consumer (ERROR_STATE) instead of going silent.
  if (streaming_ && !_arm_next()) {
    isr_error_callback();
    return;
  }

  if (notify) {
    BaseType_t higherTaskWoken = pdFALSE;
    // Notification value is the slot index (0/1), not the data
    xTaskNotifyFromISR(consumer_, filled, eSetValueWithOverwrite,
                       &higherTaskWoken);
    portYIELD_FROM_ISR(higherTaskWoken);
  }
}

void I2C::isr_error_callback() {
  streaming_ = false;
  errors_++;

  if (consumer_ == nullptr) {
    return;
  }

  // Notify the Consumer that a fault has occured
  BaseType_t higherTaskWoken = pdFALSE;

  xTaskNotifyFromISR(consumer_, ERROR_STATE, eSetValueWithOverwrite,
                     &higherTaskWoken);

  portYIELD_FROM_ISR(higherTaskWoken);
}

uint16_t I2C::get_errors() const { return errors_; }
uint16_t I2C::get_overruns() const { return overruns_; }
bool I2C::get_initialized() const { return initialized_; }

I2C *I2C::handle(I2C_HandleTypeDef *hi2c) {
  // Match on the handle itself so callbacks for handles this driver doesn't
  // own (e.g. CubeMX's hi2cN) are ignored
  for (I2C *instance : instance_registry_) {
    if (instance && hi2c == instance->hal_) {
      return instance;
    }
  }
  return nullptr;
}

void I2C::irq_event(uint8_t idx) {
  if (I2C *instance = instance_registry_[idx]) {
    HAL_I2C_EV_IRQHandler(instance->hal_);
  }
}

void I2C::irq_error(uint8_t idx) {
  if (I2C *instance = instance_registry_[idx]) {
    HAL_I2C_ER_IRQHandler(instance->hal_);
  }
}

void I2C::irq_dma(uint8_t idx) {
  if (I2C *instance = instance_registry_[idx]) {
    HAL_DMA_IRQHandler(&instance->hdma_rx_);
  }
}
