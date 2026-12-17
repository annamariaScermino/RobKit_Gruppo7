/**
  ******************************************************************************
  * @file    robokit_tof_test.c
  * @brief   Test al banco (STM32CubeIDE Live Watch + opzionale log CSV) e
  *          controllo soglie configurabili per il sensore Time-of-Flight
  *          VL53L8CX (8x8) su Scheda H7 (SPI3).
  ******************************************************************************
  */

#include "robokit_tof_test.h"
#include "stm32h7xx_hal.h"
#include "spi.h"
#include <stddef.h>
#include <stdio.h>
#if TOF_TEST_VCP_LOG
#include "usart.h"
#endif

volatile H7TofTestState g_h7_tof;

/* Buffer frame ULD statico (~1.5 KB): NON allocare sullo stack di FreeRTOS */
static VL53L8CX_ResultsData s_tof_results;

static uint8_t  retry_armed   = 0u;
static uint32_t last_retry_ms = 0u;
static uint8_t  has_frame_ts  = 0u;
static uint32_t last_frame_ms = 0u;
static uint32_t init_ok_ms    = 0u;

/* Stato debounce e isteresi */
static uint16_t cnt_warn_enter     = 0u;
static uint16_t cnt_stop_enter     = 0u;
static uint16_t cnt_front_stop     = 0u;
static uint16_t cnt_cliff_enter    = 0u;
static uint16_t cnt_comm_err       = 0u;
static uint8_t  warn_latched       = 0u;
static uint8_t  stop_latched       = 0u;
static uint8_t  front_stop_latched = 0u;
static uint8_t  cliff_latched      = 0u;
static uint8_t  fault_latched      = 0u;

static void reset_debounce_state(void)
{
  cnt_warn_enter     = 0u;
  cnt_stop_enter     = 0u;
  cnt_front_stop     = 0u;
  cnt_cliff_enter    = 0u;
  cnt_comm_err       = 0u;
  warn_latched       = 0u;
  stop_latched       = 0u;
  front_stop_latched = 0u;
  cliff_latched      = 0u;
  fault_latched      = 0u;
}

static uint8_t debounce_update(uint8_t cond, uint16_t *cnt, uint16_t limit)
{
  if (cond != 0u)
  {
    if (*cnt < limit)
    {
      (*cnt)++;
    }
    return (*cnt >= limit) ? 1u : 0u;
  }
  *cnt = 0u;
  return 0u;
}

static int16_t min_valid_mm(int16_t current_min, int16_t candidate)
{
  if (candidate < 0)
  {
    return current_min;
  }
  if ((current_min < 0) || (candidate < current_min))
  {
    return candidate;
  }
  return current_min;
}

static uint8_t get_grid_dim(void)
{
  return (H7_TOF_RESOLUTION == VL53L8CX_RESOLUTION_4X4) ? 4u : 8u;
}

static int16_t compute_kth_smallest(int16_t *vals, uint8_t count, uint8_t k)
{
  uint8_t target_idx;
  uint8_t i;
  uint8_t j;

  if (k == 0u)
  {
    k = 1u;
  }
  if (count < k)
  {
    return -1;
  }

  target_idx = (uint8_t)(k - 1u);
  for (i = 0u; i <= target_idx; i++)
  {
    uint8_t min_i = i;
    for (j = (uint8_t)(i + 1u); j < count; j++)
    {
      if (vals[j] < vals[min_i])
      {
        min_i = j;
      }
    }
    if (min_i != i)
    {
      int16_t tmp = vals[i];
      vals[i] = vals[min_i];
      vals[min_i] = tmp;
    }
  }
  return vals[target_idx];
}

static void clear_matrices_and_summaries(void)
{
  uint8_t r;
  uint8_t c;

  g_h7_tof.global_min_mm     = -1;
  g_h7_tof.roi_min_mm        = -1;
  g_h7_tof.roi_robust_min_mm = -1;
  g_h7_tof.min_zone_row      = 0u;
  g_h7_tof.min_zone_col      = 0u;
  g_h7_tof.left_min_mm       = -1;
  g_h7_tof.center_min_mm     = -1;
  g_h7_tof.right_min_mm      = -1;

  for (r = 0u; r < 8u; r++)
  {
    g_h7_tof.row_min_mm[r] = -1;
    g_h7_tof.col_min_mm[r] = -1;
    for (c = 0u; c < 8u; c++)
    {
      g_h7_tof.dist_mm[r][c]     = -1;
      g_h7_tof.status[r][c]      = 255u;
      g_h7_tof.reflectance[r][c] = 0u;
      g_h7_tof.sigma_mm[r][c]    = 0u;
    }
  }

  g_h7_tof.valid_zones_count    = 0u;
  g_h7_tof.roi_valid_count      = 0u;
  g_h7_tof.close_zones_warn     = 0u;
  g_h7_tof.close_zones_stop     = 0u;
  g_h7_tof.cliff_dist_mm        = -1;
  g_h7_tof.cliff_trigger_zones  = 0u;
  g_h7_tof.front_stop_flag      = 0u;
  g_h7_tof.tof_cliff_front_flag = 0u;
  g_h7_tof.best_free_side       = H7_TOF_FREE_NONE;
}

static void clear_state(void)
{
  g_h7_tof.init_done         = 0u;
  g_h7_tof.init_stage        = 0u;
  g_h7_tof.init_status       = VL53L8CX_STATUS_ERROR;
  g_h7_tof.last_status       = VL53L8CX_STATUS_ERROR;
  g_h7_tof.last_err_status   = 0u;
  g_h7_tof.dev_id            = 0u;
  g_h7_tof.rev_id            = 0u;
  g_h7_tof.spi_error_code    = 0u;
  g_h7_tof.data_read_size    = 0u;
  g_h7_tof.last_header_id    = 0u;
  g_h7_tof.last_footer_id    = 0u;
  g_h7_tof.resolution        = H7_TOF_RESOLUTION;
  g_h7_tof.freq_hz           = H7_TOF_FREQ_HZ;
  g_h7_tof.silicon_temp_degc = 0;
  g_h7_tof.init_retries      = 0u;

  g_h7_tof.step_count        = 0u;
  g_h7_tof.frame_ok          = 0u;
  g_h7_tof.frame_err         = 0u;
  g_h7_tof.err_drdy_count    = 0u;
  g_h7_tof.err_read_count    = 0u;
  g_h7_tof.not_ready_polls   = 0u;
  g_h7_tof.frame_period_ms   = 0u;

  clear_matrices_and_summaries();

  g_h7_tof.sanity_flags      = 0u;
  g_h7_tof.alarm_flags       = 0u;
  g_h7_tof.cmd_reset_stats   = 0u;
  g_h7_tof.cmd_reinit        = 0u;
}

static void try_init_tof(uint32_t now_ms)
{
  VL53L8CX_Configuration *dev = Robokit_ToF_GetDevHandle();
  uint8_t status;
  uint8_t is_alive = 0u;
  uint8_t dev_id = 0u;
  uint8_t rev_id = 0u;

  g_h7_tof.init_done = 0u;

  /* Fase 1: reset + lettura diagnostica raw dev_id (0xF0) e rev_id (0x0C) */
  g_h7_tof.init_stage = 1u;
  VL53L8CX_Reset_Sensor(&(dev->platform));
  status  = VL53L8CX_WrByte(&(dev->platform), 0x7fffu, 0x00u);
  status |= VL53L8CX_RdByte(&(dev->platform), 0x0000u, &dev_id);
  status |= VL53L8CX_RdByte(&(dev->platform), 0x0001u, &rev_id);
  status |= VL53L8CX_WrByte(&(dev->platform), 0x7fffu, 0x02u);
  g_h7_tof.dev_id         = dev_id;
  g_h7_tof.rev_id         = rev_id;
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  if (status != VL53L8CX_STATUS_OK)
  {
    g_h7_tof.init_status = status;
    g_h7_tof.last_status = status;
    return;
  }

  /* Fase 2: verifica is_alive */
  g_h7_tof.init_stage = 2u;
  status = vl53l8cx_is_alive(dev, &is_alive);
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  if ((status != VL53L8CX_STATUS_OK) || (is_alive == 0u))
  {
    uint8_t err = (status != VL53L8CX_STATUS_OK) ? status : VL53L8CX_STATUS_ERROR;
    g_h7_tof.init_status = err;
    g_h7_tof.last_status = err;
    return;
  }

  /* Fase 3: download firmware + boot MCU interno + calibrazioni NVM/Xtalk */
  g_h7_tof.init_stage = 3u;
  status = vl53l8cx_init(dev);
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  if (status != VL53L8CX_STATUS_OK)
  {
    g_h7_tof.init_status = status;
    g_h7_tof.last_status = status;
    return;
  }

  /* Fase 4: risoluzione */
  g_h7_tof.init_stage = 4u;
  status = vl53l8cx_set_resolution(dev, H7_TOF_RESOLUTION);
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  if (status != VL53L8CX_STATUS_OK)
  {
    g_h7_tof.init_status = status;
    g_h7_tof.last_status = status;
    return;
  }

  /* Fase 5: frequenza ranging */
  g_h7_tof.init_stage = 5u;
  status = vl53l8cx_set_ranging_frequency_hz(dev, H7_TOF_FREQ_HZ);
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  if (status != VL53L8CX_STATUS_OK)
  {
    g_h7_tof.init_status = status;
    g_h7_tof.last_status = status;
    return;
  }

  /* Fase 6: modalita' autonomous */
  g_h7_tof.init_stage = 6u;
  status = vl53l8cx_set_ranging_mode(dev, VL53L8CX_RANGING_MODE_AUTONOMOUS);
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  if (status != VL53L8CX_STATUS_OK)
  {
    g_h7_tof.init_status = status;
    g_h7_tof.last_status = status;
    return;
  }

  /* Fase 7: avvio ranging */
  g_h7_tof.init_stage = 7u;
  status = vl53l8cx_start_ranging(dev);
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  g_h7_tof.init_status    = status;
  g_h7_tof.last_status    = status;

  if (status == VL53L8CX_STATUS_OK)
  {
    g_h7_tof.init_stage     = 8u;
    g_h7_tof.init_done      = 1u;
    g_h7_tof.data_read_size = dev->data_read_size;
    init_ok_ms              = now_ms;
    has_frame_ts            = 0u;
    cnt_comm_err            = 0u;
    fault_latched           = 0u;
  }
}

void Robokit_ToFTest_ResetStats(void)
{
  g_h7_tof.step_count      = 0u;
  g_h7_tof.frame_ok        = 0u;
  g_h7_tof.frame_err       = 0u;
  g_h7_tof.err_drdy_count  = 0u;
  g_h7_tof.err_read_count  = 0u;
  g_h7_tof.not_ready_polls = 0u;
  g_h7_tof.frame_period_ms = 0u;
  g_h7_tof.last_err_status = 0u;
  g_h7_tof.last_header_id  = 0u;
  g_h7_tof.last_footer_id  = 0u;
  g_h7_tof.alarm_flags     = 0u;
  has_frame_ts             = 0u;
  init_ok_ms               = HAL_GetTick();
  reset_debounce_state();
}

void Robokit_ToFTest_Init(void)
{
  clear_state();
  retry_armed   = 0u;
  last_retry_ms = 0u;
  has_frame_ts  = 0u;
  last_frame_ms = 0u;
  init_ok_ms    = HAL_GetTick();
  reset_debounce_state();

  try_init_tof(init_ok_ms);

  if (g_h7_tof.init_done == 0u)
  {
    g_h7_tof.sanity_flags = H7_TOF_FLAG_NOT_READY;
    g_h7_tof.alarm_flags  = H7_TOF_ALARM_FAULT;
  }
}

static void process_valid_frame(uint32_t now_ms)
{
  uint8_t dim = get_grid_dim();
  uint8_t roi_row_min = H7_TOF_ROI_ROW_MIN;
  uint8_t roi_row_max = H7_TOF_ROI_ROW_MAX;
  uint8_t r;
  uint8_t c;
  int16_t roi_dists[64];
  int16_t left_dists[64];
  int16_t center_dists[64];
  int16_t right_dists[64];
  uint8_t roi_count = 0u;
  uint8_t left_cnt = 0u;
  uint8_t center_cnt = 0u;
  uint8_t right_cnt = 0u;
  uint8_t valid_total = 0u;
  uint8_t warn_zones = 0u;
  uint8_t stop_zones = 0u;
  uint8_t cliff_drop_zones = 0u;
  uint8_t cliff_floor_ok_zones = 0u;
  int16_t cliff_max_mm = -1;
  int16_t roi_min = -1;
  uint8_t min_r = 0u;
  uint8_t min_c = 0u;
  int16_t left_min = -1;
  int16_t center_min = -1;
  int16_t right_min = -1;
  int16_t row_min[8];
  int16_t col_min[8];
  int16_t robust_min;
  uint8_t flags = 0u;
  uint8_t alarms = 0u;

  for (r = 0u; r < 8u; r++)
  {
    row_min[r] = -1;
    col_min[r] = -1;
  }

  if (has_frame_ts != 0u)
  {
    g_h7_tof.frame_period_ms = (uint32_t)(now_ms - last_frame_ms);
  }
  last_frame_ms = now_ms;
  has_frame_ts  = 1u;

  g_h7_tof.frame_ok++;
  g_h7_tof.silicon_temp_degc = s_tof_results.silicon_temp_degc;
  g_h7_tof.global_min_mm = Robokit_ToF_GetMinDistanceMm(&s_tof_results, H7_TOF_RESOLUTION);

  for (r = 0u; r < 8u; r++)
  {
    for (c = 0u; c < 8u; c++)
    {
      if ((r >= dim) || (c >= dim))
      {
        g_h7_tof.dist_mm[r][c]     = -1;
        g_h7_tof.status[r][c]      = 255u;
        g_h7_tof.reflectance[r][c] = 0u;
        g_h7_tof.sigma_mm[r][c]    = 0u;
        continue;
      }

      uint8_t  z      = (uint8_t)((r * dim) + c);
      uint32_t idx    = (uint32_t)z * VL53L8CX_NB_TARGET_PER_ZONE;
      uint8_t  nb_tgt = s_tof_results.nb_target_detected[z];
      uint8_t  st     = s_tof_results.target_status[idx];
      int16_t  d_mm   = s_tof_results.distance_mm[idx];
      uint8_t  refl   = s_tof_results.reflectance[idx];
      uint16_t sigma  = s_tof_results.range_sigma_mm[idx];
      uint8_t  valid  = 0u;

      g_h7_tof.status[r][c]      = st;
      g_h7_tof.reflectance[r][c] = refl;
      g_h7_tof.sigma_mm[r][c]    = sigma;

      if ((nb_tgt > 0u) &&
          ((st == 5u) || (st == 9u)) &&
          (d_mm >= H7_TOF_MIN_VALID_MM) &&
          (d_mm <= H7_TOF_MAX_VALID_MM) &&
          ((H7_TOF_MAX_SIGMA_MM == 0u) || (sigma <= H7_TOF_MAX_SIGMA_MM)))
      {
        valid = 1u;
      }

      if (valid != 0u)
      {
        g_h7_tof.dist_mm[r][c] = d_mm;
        valid_total++;
        row_min[r] = min_valid_mm(row_min[r], d_mm);
        col_min[c] = min_valid_mm(col_min[c], d_mm);

        if ((r >= roi_row_min) && (r <= roi_row_max))
        {
          roi_dists[roi_count++] = d_mm;
          if ((roi_min < 0) || (d_mm < roi_min))
          {
            roi_min = d_mm;
            min_r   = r;
            min_c   = c;
          }

          if (d_mm < H7_TOF_WARN_ENTER_MM)
          {
            warn_zones++;
          }
          if (d_mm < H7_TOF_STOP_ENTER_MM)
          {
            stop_zones++;
          }

          if (c <= H7_TOF_LEFT_COL_MAX)
          {
            left_dists[left_cnt++] = d_mm;
          }
          else if (c >= H7_TOF_RIGHT_COL_MIN)
          {
            right_dists[right_cnt++] = d_mm;
          }
          else
          {
            center_dists[center_cnt++] = d_mm;
          }
        }
      }
      else
      {
        g_h7_tof.dist_mm[r][c] = -1;
      }

      /* Cliff Detection: fascia pavimento anteriore (righe 5..7, col 2..5) */
      if ((r >= H7_TOF_CLIFF_ROW_MIN) && (r <= H7_TOF_CLIFF_ROW_MAX) &&
          (c >= H7_TOF_CLIFF_COL_MIN) && (c <= H7_TOF_CLIFF_COL_MAX))
      {
        if (valid != 0u)
        {
          if ((cliff_max_mm < 0) || (d_mm > cliff_max_mm))
          {
            cliff_max_mm = d_mm;
          }
          if (d_mm > H7_TOF_CLIFF_ENTER_MM)
          {
            cliff_drop_zones++;
          }
          else if (d_mm <= H7_TOF_CLIFF_EXIT_MM)
          {
            cliff_floor_ok_zones++;
          }
        }
        else if (nb_tgt == 0u)
        {
          /* Nessun target nella fascia pavimento: vuoto/gradino oltre portata */
          cliff_drop_zones++;
        }
      }
    }
  }

  for (r = 0u; r < 8u; r++)
  {
    g_h7_tof.row_min_mm[r] = row_min[r];
    g_h7_tof.col_min_mm[r] = col_min[r];
  }

  robust_min = compute_kth_smallest(roi_dists,    roi_count,  H7_TOF_MIN_ZONES_TRIGGER);
  left_min   = compute_kth_smallest(left_dists,   left_cnt,   H7_TOF_MIN_ZONES_TRIGGER);
  center_min = compute_kth_smallest(center_dists, center_cnt, H7_TOF_MIN_ZONES_TRIGGER);
  right_min  = compute_kth_smallest(right_dists,  right_cnt,  H7_TOF_MIN_ZONES_TRIGGER);

  g_h7_tof.roi_min_mm        = roi_min;
  g_h7_tof.roi_robust_min_mm = robust_min;
  g_h7_tof.min_zone_row      = min_r;
  g_h7_tof.min_zone_col      = min_c;
  g_h7_tof.left_min_mm       = left_min;
  g_h7_tof.center_min_mm     = center_min;
  g_h7_tof.right_min_mm      = right_min;
  g_h7_tof.valid_zones_count = valid_total;
  g_h7_tof.roi_valid_count   = roi_count;
  g_h7_tof.close_zones_warn  = warn_zones;
  g_h7_tof.close_zones_stop  = stop_zones;

  if (roi_count == 0u)
  {
    flags |= H7_TOF_FLAG_NO_VALID_TARGET;
  }

  /* Isteresi + debounce per fascia WARNING */
  if (warn_latched == 0u)
  {
    uint8_t cond_warn = ((robust_min >= 0) && (robust_min < H7_TOF_WARN_ENTER_MM)) ? 1u : 0u;
    if (debounce_update(cond_warn, &cnt_warn_enter, H7_TOF_DEBOUNCE_WARN_FRAMES) != 0u)
    {
      warn_latched = 1u;
    }
  }
  else
  {
    if ((robust_min < 0) || (robust_min >= H7_TOF_WARN_EXIT_MM))
    {
      warn_latched   = 0u;
      cnt_warn_enter = 0u;
    }
  }

  /* Isteresi + debounce per fascia STOP */
  if (stop_latched == 0u)
  {
    uint8_t cond_stop = ((robust_min >= 0) && (robust_min < H7_TOF_STOP_ENTER_MM)) ? 1u : 0u;
    if (debounce_update(cond_stop, &cnt_stop_enter, H7_TOF_DEBOUNCE_STOP_FRAMES) != 0u)
    {
      stop_latched = 1u;
    }
  }
  else
  {
    if ((robust_min < 0) || (robust_min >= H7_TOF_STOP_EXIT_MM))
    {
      stop_latched   = 0u;
      cnt_stop_enter = 0u;
    }
  }

  /* Isteresi + debounce per Front Stop a 15 cm (colonne 2..5) */
  if (front_stop_latched == 0u)
  {
    uint8_t cond_fstop = ((center_min >= 0) && (center_min <= H7_TOF_FRONT_STOP_ENTER_MM)) ? 1u : 0u;
    if (debounce_update(cond_fstop, &cnt_front_stop, H7_TOF_DEBOUNCE_STOP_FRAMES) != 0u)
    {
      front_stop_latched = 1u;
    }
  }
  else
  {
    if ((center_min < 0) || (center_min >= H7_TOF_FRONT_STOP_EXIT_MM))
    {
      front_stop_latched = 0u;
      cnt_front_stop     = 0u;
    }
  }

  /* Isteresi + debounce per Cliff Detection a 25 cm (righe 5..7, col 2..5) */
  if (cliff_latched == 0u)
  {
    uint8_t cond_cliff = (cliff_drop_zones >= H7_TOF_CLIFF_MIN_ZONES) ? 1u : 0u;
    if (debounce_update(cond_cliff, &cnt_cliff_enter, H7_TOF_DEBOUNCE_CLIFF_FRAMES) != 0u)
    {
      cliff_latched = 1u;
    }
  }
  else
  {
    if ((cliff_drop_zones < H7_TOF_CLIFF_MIN_ZONES) &&
        (cliff_floor_ok_zones >= H7_TOF_CLIFF_MIN_ZONES))
    {
      cliff_latched   = 0u;
      cnt_cliff_enter = 0u;
    }
  }

  /* Scelta percorso libero (Left col 0..1 vs Right col 6..7) */
  {
    int16_t eff_left  = (left_min  < 0) ? (int16_t)(H7_TOF_MAX_VALID_MM + 1) : left_min;
    int16_t eff_right = (right_min < 0) ? (int16_t)(H7_TOF_MAX_VALID_MM + 1) : right_min;
    if ((eff_left < H7_TOF_SIDE_FREE_MIN_MM) && (eff_right < H7_TOF_SIDE_FREE_MIN_MM))
    {
      g_h7_tof.best_free_side = H7_TOF_FREE_NONE;
    }
    else if (eff_left >= eff_right)
    {
      g_h7_tof.best_free_side = H7_TOF_FREE_LEFT;
    }
    else
    {
      g_h7_tof.best_free_side = H7_TOF_FREE_RIGHT;
    }
  }

  if (warn_latched != 0u)
  {
    alarms |= H7_TOF_ALARM_OBSTACLE_WARN;
  }
  if (stop_latched != 0u)
  {
    alarms |= H7_TOF_ALARM_OBSTACLE_STOP;
  }
  if ((left_min >= 0) && (left_min < H7_TOF_SIDE_WARN_MM))
  {
    alarms |= H7_TOF_ALARM_LEFT_CLOSE;
  }
  if ((center_min >= 0) && (center_min < H7_TOF_WARN_ENTER_MM))
  {
    alarms |= H7_TOF_ALARM_CENTER_CLOSE;
  }
  if ((right_min >= 0) && (right_min < H7_TOF_SIDE_WARN_MM))
  {
    alarms |= H7_TOF_ALARM_RIGHT_CLOSE;
  }
  if (front_stop_latched != 0u)
  {
    alarms |= H7_TOF_ALARM_FRONT_STOP;
  }
  if (cliff_latched != 0u)
  {
    alarms |= H7_TOF_ALARM_CLIFF_FRONT;
  }

  cnt_comm_err  = 0u;
  fault_latched = 0u;

  g_h7_tof.cliff_dist_mm        = cliff_max_mm;
  g_h7_tof.cliff_trigger_zones  = cliff_drop_zones;
  g_h7_tof.front_stop_flag      = front_stop_latched;
  g_h7_tof.tof_cliff_front_flag = cliff_latched;
  g_h7_tof.sanity_flags         = flags;
  g_h7_tof.alarm_flags          = alarms;
}

void Robokit_ToFTest_Step(uint32_t now_ms)
{
  uint8_t ready = 0u;
  uint8_t status;

  if (g_h7_tof.cmd_reinit != 0u)
  {
    g_h7_tof.cmd_reinit = 0u;
    Robokit_ToFTest_Init();
    return;
  }

  if (g_h7_tof.cmd_reset_stats != 0u)
  {
    g_h7_tof.cmd_reset_stats = 0u;
    Robokit_ToFTest_ResetStats();
  }

  g_h7_tof.step_count++;

  if (g_h7_tof.init_done == 0u)
  {
    if (retry_armed == 0u)
    {
      last_retry_ms = now_ms;
      retry_armed   = 1u;
    }
    else if ((uint32_t)(now_ms - last_retry_ms) >= H7_TOF_INIT_RETRY_MS)
    {
      last_retry_ms = now_ms;
      g_h7_tof.init_retries++;
      try_init_tof(now_ms);
      if (g_h7_tof.init_done != 0u)
      {
        retry_armed = 0u;
      }
    }

    if (g_h7_tof.init_done == 0u)
    {
      g_h7_tof.sanity_flags = H7_TOF_FLAG_NOT_READY;
      g_h7_tof.alarm_flags  = H7_TOF_ALARM_FAULT;
      return;
    }
  }

  status = Robokit_ToF_IsDataReady(&ready);
  g_h7_tof.last_status = status;

  if (status != VL53L8CX_STATUS_OK)
  {
    g_h7_tof.frame_err++;
    g_h7_tof.err_drdy_count++;
    g_h7_tof.last_err_status = status;
    g_h7_tof.spi_error_code  = hspi3.ErrorCode;
    g_h7_tof.sanity_flags |= H7_TOF_FLAG_COMM_ERR;
    if (debounce_update(1u, &cnt_comm_err, H7_TOF_DEBOUNCE_FAULT_ERRORS) != 0u)
    {
      fault_latched = 1u;
      g_h7_tof.alarm_flags |= H7_TOF_ALARM_FAULT;
    }
    return;
  }

  if (ready == 0u)
  {
    uint32_t ref_ms = (has_frame_ts != 0u) ? last_frame_ms : init_ok_ms;
    g_h7_tof.not_ready_polls++;
    if ((uint32_t)(now_ms - ref_ms) >= H7_TOF_STALE_TIMEOUT_MS)
    {
      g_h7_tof.sanity_flags |= H7_TOF_FLAG_FRAME_STALE;
      fault_latched = 1u;
      g_h7_tof.alarm_flags |= H7_TOF_ALARM_FAULT;
    }
    return;
  }

  status = Robokit_ToF_Read(&s_tof_results);
  g_h7_tof.last_status    = status;
  g_h7_tof.spi_error_code = hspi3.ErrorCode;
  {
    VL53L8CX_Configuration *dev = Robokit_ToF_GetDevHandle();
    if ((dev->data_read_size >= 16u) &&
        (dev->data_read_size <= VL53L8CX_TEMPORARY_BUFFER_SIZE))
    {
      uint16_t hid = (uint16_t)(((uint16_t)dev->temp_buffer[0x8] << 8) |
                                ((uint16_t)dev->temp_buffer[0x9]));
      uint16_t fid = (uint16_t)(((uint16_t)dev->temp_buffer[dev->data_read_size - 4u] << 8) |
                                ((uint16_t)dev->temp_buffer[dev->data_read_size - 3u]));
      g_h7_tof.last_header_id = hid;
      g_h7_tof.last_footer_id = fid;
    }
  }

  if (status != VL53L8CX_STATUS_OK)
  {
    uint8_t err_flags = H7_TOF_FLAG_COMM_ERR;

    g_h7_tof.frame_err++;
    g_h7_tof.err_read_count++;
    g_h7_tof.last_err_status = status;
    if (status == VL53L8CX_STATUS_CORRUPTED_FRAME)
    {
      err_flags |= H7_TOF_FLAG_CORRUPTED_FRAME;
    }
    if (status == VL53L8CX_STATUS_LASER_SAFETY)
    {
      err_flags |= H7_TOF_FLAG_LASER_SAFETY;
      fault_latched = 1u;
    }

    g_h7_tof.sanity_flags |= err_flags;
    if ((fault_latched != 0u) ||
        (debounce_update(1u, &cnt_comm_err, H7_TOF_DEBOUNCE_FAULT_ERRORS) != 0u))
    {
      fault_latched = 1u;
      g_h7_tof.alarm_flags |= H7_TOF_ALARM_FAULT;
    }
    return;
  }

  process_valid_frame(now_ms);

#if TOF_TEST_VCP_LOG
  {
    static char s_tof_csv_buf[448];
    int n;

    if (huart3.gState == HAL_UART_STATE_READY)
    {
      n = Robokit_ToFTest_FormatCsv(now_ms, s_tof_csv_buf, sizeof(s_tof_csv_buf));
      if (n > 0)
      {
        (void)HAL_UART_Transmit(&huart3, (uint8_t *)s_tof_csv_buf, (uint16_t)n, 40u);
      }
    }

    if (((g_h7_tof.frame_ok & 1u) == 0u) && (huart3.gState == HAL_UART_STATE_READY))
    {
      n = Robokit_ToFTest_FormatMatrixCsv(now_ms, s_tof_csv_buf, sizeof(s_tof_csv_buf));
      if (n > 0)
      {
        (void)HAL_UART_Transmit(&huart3, (uint8_t *)s_tof_csv_buf, (uint16_t)n, 60u);
      }
    }
  }
#endif
}

int Robokit_ToFTest_FormatCsv(uint32_t now_ms, char *buf, size_t buf_size)
{
  int n;

  if ((buf == NULL) || (buf_size == 0u))
  {
    return 0;
  }

  n = snprintf(buf, buf_size,
               "T,%lu,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%lu,"
               "%d,%d,%d,%d,%d,%d,%d,%d,"
               "%d,%d,%d,%d,%d,%d,%d,%d\r\n",
               (unsigned long)now_ms,
               (int)g_h7_tof.global_min_mm,
               (int)g_h7_tof.roi_min_mm,
               (int)g_h7_tof.roi_robust_min_mm,
               (int)g_h7_tof.left_min_mm,
               (int)g_h7_tof.center_min_mm,
               (int)g_h7_tof.right_min_mm,
               (unsigned int)g_h7_tof.valid_zones_count,
               (unsigned int)g_h7_tof.roi_valid_count,
               (unsigned int)g_h7_tof.sanity_flags,
               (unsigned int)g_h7_tof.alarm_flags,
               (unsigned long)g_h7_tof.frame_err,
               (int)g_h7_tof.row_min_mm[0], (int)g_h7_tof.row_min_mm[1],
               (int)g_h7_tof.row_min_mm[2], (int)g_h7_tof.row_min_mm[3],
               (int)g_h7_tof.row_min_mm[4], (int)g_h7_tof.row_min_mm[5],
               (int)g_h7_tof.row_min_mm[6], (int)g_h7_tof.row_min_mm[7],
               (int)g_h7_tof.col_min_mm[0], (int)g_h7_tof.col_min_mm[1],
               (int)g_h7_tof.col_min_mm[2], (int)g_h7_tof.col_min_mm[3],
               (int)g_h7_tof.col_min_mm[4], (int)g_h7_tof.col_min_mm[5],
               (int)g_h7_tof.col_min_mm[6], (int)g_h7_tof.col_min_mm[7]);
  if ((n <= 0) || ((size_t)n >= buf_size))
  {
    return 0;
  }
  return n;
}

int Robokit_ToFTest_FormatMatrixCsv(uint32_t now_ms, char *buf, size_t buf_size)
{
  size_t pos = 0u;
  int n;
  uint8_t r;
  uint8_t c;

  if ((buf == NULL) || (buf_size < 16u))
  {
    return 0;
  }

  n = snprintf(buf, buf_size, "M,%lu", (unsigned long)now_ms);
  if ((n <= 0) || ((size_t)n >= buf_size))
  {
    return 0;
  }
  pos = (size_t)n;

  for (r = 0u; r < 8u; r++)
  {
    for (c = 0u; c < 8u; c++)
    {
      n = snprintf(buf + pos, buf_size - pos, ",%d", (int)g_h7_tof.dist_mm[r][c]);
      if ((n <= 0) || ((size_t)n >= (buf_size - pos)))
      {
        return 0;
      }
      pos += (size_t)n;
    }
  }

  if ((pos + 3u) > buf_size)
  {
    return 0;
  }
  buf[pos++] = '\r';
  buf[pos++] = '\n';
  buf[pos]   = '\0';
  return (int)pos;
}
