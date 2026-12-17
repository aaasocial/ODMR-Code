                                                                                                                                                  #include <SPI.h>
#include "adf4350.h"

#define LED_PIN 2

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#define i2c_Address 0x3c
#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels
#define OLED_RESET -1   //   QT-PY / XIAO


#define COM_PIN 26 //32 // sets pin 26 to be the slave-select pin for PLL
#define ADC_PIN 34
ADF4350 PLL(COM_PIN, ADC_PIN); // declares object PLL of type ADF4350. Will initialize it below.

int MINVAL_ADC = 1750;
int MAXVAL_ADC = 1500; // moved to adf4350.h
int VAL_DIV = 11;
int CALIBRATION_COUNT = 3; // CHANGED from 10: each sweep now takes ~2.5 s, so 10 meant a 50 s wait
int CUM_PLOT_SCALE = 1375; // cumulative plot scaling base
int CUM_PLOT_DIV = 3;//1.5; // cumulative plot divider 
int PT_OFFSET = 7;

int prev_val = 0;
int cum_ctr = 0; // cumulative counter

// ---- ADDED: output to the computer -----------------------------------------
// Two kinds of output, chosen by OUTPUT_MODE. You can also switch while it is
// running by typing p or t into the Serial Monitor / Plotter message box.
//   1 = picture for the Serial Plotter. That window shows the last 50 points,
//       so each frame is one whole sweep squeezed into exactly 50 points.
//       Left edge = 2806 MHz, right edge = 2933.75 MHz.
//   2 = table for the Serial Monitor: one row per frequency, all 512 of them,
//       as "freq_GHz,photodiode_mV". Copy it out, or run tools/save_sweeps.py
//       to save every sweep to a CSV file automatically.
//   3 = copy of the OLED screen for the Serial Plotter: the same bar heights
//       the screen draws (0 to 40 pixels), sent after every sweep, squeezed
//       from the screen's 128 columns into the plotter's 50 points.
//       "average_dot" is the height of the newest dot in the top strip.
//       "bottom" and "top" are fixed lines at 0 and 64 so the plotter keeps
//       the same scale as the 64-pixel-high screen. Type o to switch to it.
// PLOT_SWEEPS sweeps are averaged into each frame or table (modes 1 and 2).
// The frequencies assume the ADF4351 board has a 25 MHz reference oscillator.
#define SWEEP_STEPS 512            // CHANGED for the wide sweep
#define STEPS_PER_COLUMN (SWEEP_STEPS / 128)   // sweep steps drawn in each of the screen's 128 columns
#define PLOT_POINTS 50
#define SWEEP_START_MHZ 2806.0
#define SWEEP_STEP_MHZ 0.25
int OUTPUT_MODE = 3;
int PLOT_SWEEPS = 2;
long plot_sum[SWEEP_STEPS];   // starts at zero
int plot_sweeps_done = 0;
long frame_count = 0;
void send_plot_frame();
void send_table_frame();
int oled_col[SWEEP_STEPS];    // bar value the screen used for each column
int oled_dot = 0;             // screen row of the newest average dot (0 = top)
void send_oled_frame();
// ---- end of added block ----------------------------------------------------

// ---- CHANGED: live display with a fixed scale ---------------------------------
// Draws the raw readings column by column as the sweep runs, like the original.
// The scale is fixed, so a bump of a given size always has the same height.
//   FOLLOW_LEVEL = true : the window is WINDOW_MV tall and is re-centred on the
//                         middle reading of the previous sweep, so it works at any
//                         light level. With WINDOW_MV = 38 one pixel is 1 mV, so a
//                         7 mV bump is 7 pixels tall.
//   FOLLOW_LEVEL = false: the window is fixed between WINDOW_LO and WINDOW_HI.
//                         Note 1300-1500 is 200 mV over 38 pixels, about 5 mV per
//                         pixel, so a 7 mV bump would be only 1 pixel tall.
bool FOLLOW_LEVEL = true;
int WINDOW_MV = 38;                // height of the window in mV when following the level
int WINDOW_LO = 1300;              // fixed window, used when FOLLOW_LEVEL is false
int WINDOW_HI = 1500;
const int BAR_MAX = 38;            // tallest bar in pixels
int win_lo = 1300;                 // window currently in use
int win_hi = 1338;
int sweep_raw[SWEEP_STEPS];

// ADDED: peak gap and magnetic field read-out (second line of text on the screen).
// The two peaks are found on a cleaned, running average of the sweeps, not on the raw
// trace, because single-sweep noise would make the peak positions jump about.
//   field along the NV axis = sqrt(gap^2 - ZERO_GAP^2) / 2 / 28 MHz per mT
// ZERO_GAP_MHZ is the gap your diamond shows with no magnet (strain). Measured: about 5.
float ZERO_GAP_MHZ = 5.0;
const float GAMMA_MHZ_PER_UT = 0.028;   // 28 MHz per millitesla
const float MIN_SPAN_MV = 12.0;         // the graph never zooms in further than this
const float KEEP = 0.75;                // weight of the old average (closer to 1 = steadier, slower)
const int MIN_SEP_STEPS = 10;           // peaks must be at least 2.5 MHz apart
const float MIN_VALLEY_MV = 1.0;        // and have a dip at least this deep between them
float avg_shape[SWEEP_STEPS];
bool shape_started = false;
const int REFINE_STEPS = 4;              // half-width of the parabola fit, about 1 MHz
float gap_mhz = -1;                     // -1 = two peaks not found
float field_ut = 0;
void update_gap();
// ---- end of changed block ---------------------------------------------------

bool screen = true;
// if the above line is set to 'false' then comment out this next line... -MC
Adafruit_SH1106G display = Adafruit_SH1106G(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void setup(){
  delay(250); // wait for the OLED to power up
  if (screen){
    display.begin(i2c_Address, true); // Address 0x3C default
    display.clearDisplay();
  }
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  Serial.begin(115200) ;
  while(!Serial){};
  delay(250); // give it a sec to warm up
  Serial.println("Let's cook...");
  PLL.init(2870, 10); // initialize the PLL to output 400 Mhz, using an
                            // onboard reference of 10Mhz
  delay(500);
  digitalWrite(LED_PIN, LOW);
  delay(1000);
  digitalWrite(LED_PIN, HIGH);
  PLL.send_2870();
  digitalWrite(LED_PIN, LOW);
  delay(2000);
  //PLL.send_sweep();
  calibrate();
}

void loop() {
  long total = 0;
  if (!FOLLOW_LEVEL){ win_lo = WINDOW_LO; win_hi = WINDOW_HI; }
  for(int i = 0; i < SWEEP_STEPS; i++){
    int ADC_out = PLL.send_sweep_step(i);
    plot_sum[i] += ADC_out;        // collect this reading for the computer output
    sweep_raw[i] = ADC_out;
    total += ADC_out;
    if (screen && (i % 16 == 15)){   // progress line between the text and the graph
      display.drawLine(0, 22, i / STEPS_PER_COLUMN, 22, SH110X_WHITE);
      display.display();
    }
  }
  int sweep_avg = total / SWEEP_STEPS;

  // middle reading of this sweep (median), used to centre the window for the next sweep
  static int sorted[SWEEP_STEPS];
  for (int i = 0; i < SWEEP_STEPS; i++){
    int v = sweep_raw[i]; int j = i - 1;
    while (j >= 0 && sorted[j] > v){ sorted[j + 1] = sorted[j]; j--; }
    sorted[j + 1] = v;
  }
  int middle = sorted[SWEEP_STEPS / 2];
  if (FOLLOW_LEVEL){
    win_lo = middle - WINDOW_MV / 2;
    win_hi = win_lo + WINDOW_MV;
  }
  oled_dot = 63;
  update_gap();

  // CHANGED: the graph is the cleaned running average, stretched to fill the bar area
  float lo = 1e9, hi = -1e9;
  for (int i = 0; i < SWEEP_STEPS; i++){
    if (avg_shape[i] < lo){ lo = avg_shape[i]; }
    if (avg_shape[i] > hi){ hi = avg_shape[i]; }
  }
  float span = hi - lo;
  float draw_span = span < MIN_SPAN_MV ? MIN_SPAN_MV : span;
  for (int i = 0; i < SWEEP_STEPS; i++){
    int bar = (int)((avg_shape[i] - lo) * BAR_MAX / draw_span + 0.5);
    if (bar < 0){ bar = 0; }
    if (bar > BAR_MAX){ bar = BAR_MAX; }
    oled_col[i] = bar;
  }

  if (screen){
    display.clearDisplay();
    for (int c = 0; c < 128; c++){               // each column is the average of its sweep steps
      int sum = 0;
      for (int k = 0; k < STEPS_PER_COLUMN; k++){ sum += oled_col[c * STEPS_PER_COLUMN + k]; }
      int bar = (sum + STEPS_PER_COLUMN / 2) / STEPS_PER_COLUMN;
      if (bar > 0){
        display.drawLine(c, display.height() - 1, c, display.height() - bar, SH110X_WHITE);
      }
    }
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(0, 0);
    display.print(sweep_avg);
    display.print("mV bump ");
    display.print((int)(span + 0.5));
    display.print("mV");
    display.setCursor(0, 12);
    if (gap_mhz < 0){
      display.print("gap --  B --");
    } else {
      display.print("gap ");
      display.print(gap_mhz, 2);
      display.print("MHz B ");
      display.print(field_ut, 1);
      display.print("uT");
    }
    display.display();
  }

  // p, t or o typed on the computer switches between millivolt picture, table and copy of the OLED screen.
  while (Serial.available() > 0){
    char c = Serial.read();
    if (c == 'p' || c == 'P'){ OUTPUT_MODE = 1; }
    if (c == 't' || c == 'T'){ OUTPUT_MODE = 2; }
    if (c == 'o' || c == 'O'){ OUTPUT_MODE = 3; }
  }

  if (OUTPUT_MODE == 3){ send_oled_frame(); }

  plot_sweeps_done++;
  if (plot_sweeps_done >= PLOT_SWEEPS){
    frame_count++;
    if (OUTPUT_MODE == 2){ send_table_frame(); }
    if (OUTPUT_MODE == 1){ send_plot_frame(); }
    for (int i = 0; i < SWEEP_STEPS; i++){ plot_sum[i] = 0; }
    plot_sweeps_done = 0;
  }
}

// ADDED: cleans the sweep just finished, folds it into the running average, finds the
// two peaks and works out the gap between them and the field that gap corresponds to.
void update_gap(){
  static bool good[SWEEP_STEPS];
  static float cleaned[SWEEP_STEPS];
  static float sm[SWEEP_STEPS];
  int n_good = 0;
  for (int i = 0; i < SWEEP_STEPS; i++){            // discard readings inside a sharp drop
    int hi = sweep_raw[i];
    for (int j = i - 4; j <= i + 4; j++){
      if (j >= 0 && j < SWEEP_STEPS && sweep_raw[j] > hi){ hi = sweep_raw[j]; }
    }
    good[i] = (sweep_raw[i] >= hi - 4);
    if (good[i]){ n_good++; }
  }
  if (n_good >= 80){
    double sx = 0, sy = 0, sxx = 0, sxy = 0;        // straight-line fit, to remove the slope
    for (int i = 0; i < SWEEP_STEPS; i++){
      if (good[i]){ sx += i; sy += sweep_raw[i]; sxx += (double)i * i; sxy += (double)i * sweep_raw[i]; }
    }
    double slope = (n_good * sxy - sx * sy) / (n_good * sxx - sx * sx);
    double offset = (sy - slope * sx) / n_good;
    float last = 0, biggest = 0; int first_good = -1;
    for (int i = 0; i < SWEEP_STEPS; i++){
      if (good[i]){ last = sweep_raw[i] - (offset + slope * i); if (first_good < 0){ first_good = i; } }
      cleaned[i] = last;
      if (fabs(last) > biggest){ biggest = fabs(last); }
    }
    for (int i = 0; i < first_good; i++){ cleaned[i] = cleaned[first_good]; }
    if (biggest < 30){                               // a sweep with a jump in it is left out
      for (int i = 0; i < SWEEP_STEPS; i++){
        avg_shape[i] = shape_started ? KEEP * avg_shape[i] + (1.0 - KEEP) * cleaned[i] : cleaned[i];
      }
      shape_started = true;
    }
  }
  if (!shape_started){ gap_mhz = -1; return; }

  for (int i = 0; i < SWEEP_STEPS; i++){            // light smoothing, 5 steps wide (about 1 MHz)
    float t = 0; int n = 0;
    for (int j = i - 2; j <= i + 2; j++){ if (j >= 0 && j < SWEEP_STEPS){ t += avg_shape[j]; n++; } }
    sm[i] = t / n;
  }
  int p1 = 0;                                        // highest point
  for (int i = 1; i < SWEEP_STEPS; i++){ if (sm[i] > sm[p1]){ p1 = i; } }
  int p2 = -1;                                       // highest other peak with a real dip in between
  for (int i = 3; i < SWEEP_STEPS - 3; i++){
    if (abs(i - p1) < MIN_SEP_STEPS){ continue; }
    bool is_peak = true;
    for (int j = i - 3; j <= i + 3; j++){ if (sm[j] > sm[i]){ is_peak = false; } }
    if (!is_peak){ continue; }
    int a = min(i, p1), b = max(i, p1);
    float valley = sm[a];
    for (int j = a; j <= b; j++){ if (sm[j] < valley){ valley = sm[j]; } }
    if (valley > sm[i] - MIN_VALLEY_MV){ continue; }
    if (p2 < 0 || sm[i] > sm[p2]){ p2 = i; }
  }
  if (p2 < 0){ gap_mhz = -1; return; }
  // CHANGED: each peak position is refined to a fraction of a step by fitting a parabola
  // through the peak and the points a few steps either side of it.
  float pos[2]; int pk[2] = { p1, p2 };
  for (int k = 0; k < 2; k++){
    int i = pk[k], h = REFINE_STEPS;
    pos[k] = i;
    if (i - h >= 0 && i + h < SWEEP_STEPS){
      float a = sm[i - h], b = sm[i], c = sm[i + h];
      float curve = a - 2 * b + c;
      if (curve < 0){ pos[k] = i + 0.5 * h * (a - c) / curve; }
    }
  }
  gap_mhz = fabs(pos[1] - pos[0]) * SWEEP_STEP_MHZ;
  float d = gap_mhz * gap_mhz - ZERO_GAP_MHZ * ZERO_GAP_MHZ;
  field_ut = d > 0 ? sqrt(d) / 2.0 / GAMMA_MHZ_PER_UT : 0;
}

void calibrate(){
  // warm up the microwave generator and it's gain stage,
  // then characterize it and calibrate the values for scaling for display.
  if (screen){
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(2, 2);
    display.println("Calibrating...");
    display.display();
  }
  int ctr = 0;
  int cum_avg = 0;
  int max_ca = 0;
  do{ // warm-up run
    for(int i = 0; i < SWEEP_STEPS; i++){
      int ADC_out = PLL.send_sweep_step(i);
    }
    ctr++;
  } while(ctr < CALIBRATION_COUNT);
  ctr = 0;
  do {
    int cum_avg = 0;
    for(int i = 0; i < SWEEP_STEPS; i++){
      int ADC_out = PLL.send_sweep_step(i);
      cum_avg += ADC_out;
      if (ADC_out > MAXVAL_ADC){
        MAXVAL_ADC = ADC_out;
      }
      if (ADC_out < MINVAL_ADC && ADC_out > 1100){ 
        // reduce it, but not below 1.1V...
        MINVAL_ADC = ADC_out-25;
      }
    }
    ctr++;
    cum_avg /= SWEEP_STEPS;
    if (cum_avg < CUM_PLOT_SCALE) {CUM_PLOT_SCALE = cum_avg + 25;}
    if (cum_avg > max_ca) {max_ca = cum_avg;}
  } while(ctr < CALIBRATION_COUNT);
  CUM_PLOT_DIV = ((max_ca - CUM_PLOT_SCALE) / 25) + 2;
  VAL_DIV = (MAXVAL_ADC - MINVAL_ADC)/40; 
  if (screen){
    display.clearDisplay();
  }
}

// ADDED: sends one sweep, averaged over PLOT_SWEEPS sweeps and squeezed into
// PLOT_POINTS points, as "signal:<mV>,mean:<mV>" lines for the Serial Plotter.
void send_plot_frame(){
  long total = 0;
  for (int i = 0; i < SWEEP_STEPS; i++){ total += plot_sum[i]; }
  int mean_mv = total / ((long)SWEEP_STEPS * PLOT_SWEEPS);

  for (int j = 0; j < PLOT_POINTS; j++){
    int first = (j * SWEEP_STEPS) / PLOT_POINTS;       // first sweep step in this point
    int last  = ((j + 1) * SWEEP_STEPS) / PLOT_POINTS; // one past the last step
    long sum = 0;
    for (int i = first; i < last; i++){ sum += plot_sum[i]; }
    int value_mv = sum / ((long)(last - first) * PLOT_SWEEPS);
    Serial.print("signal:");
    Serial.print(value_mv);
    Serial.print(",mean:");
    Serial.println(mean_mv);
  }
}

// ADDED: sends one sweep, averaged over PLOT_SWEEPS sweeps, as a table with one
// row for each of the 256 frequencies. Lines starting with # are comments.
void send_table_frame(){
  Serial.print("# sweep ");
  Serial.print(frame_count);
  Serial.print(" (average of ");
  Serial.print(PLOT_SWEEPS);
  Serial.println(" sweeps)");
  Serial.println("freq_GHz,photodiode_mV");
  for (int i = 0; i < SWEEP_STEPS; i++){
    float freq_ghz = (SWEEP_START_MHZ + i * SWEEP_STEP_MHZ) / 1000.0;
    int value_mv = plot_sum[i] / PLOT_SWEEPS;
    Serial.print(freq_ghz, 5);
    Serial.print(",");
    Serial.println(value_mv);
  }
}

// ADDED: sends a copy of what the OLED shows, for the Serial Plotter.
// "screen" is the height in pixels of the bars the screen just drew: the screen
// draws nothing for values of 0 or less and never draws higher than 40.
// "average_dot" is the height above the bottom of the screen of the newest dot
// in the top strip (pinned to 0 or 64 when the dot falls off the screen).
void send_oled_frame(){
  int dot_height = 63 - oled_dot;
  if (dot_height < 0){ dot_height = 0; }
  if (dot_height > 64){ dot_height = 64; }

  for (int j = 0; j < PLOT_POINTS; j++){
    int first = (j * SWEEP_STEPS) / PLOT_POINTS;       // first screen column in this point
    int last  = ((j + 1) * SWEEP_STEPS) / PLOT_POINTS; // one past the last column
    long sum = 0;
    for (int i = first; i < last; i++){
      int bar = oled_col[i];
      if (bar < 0){ bar = 0; }
      if (bar > 40){ bar = 40; }
      sum += bar;
    }
    int bar_px = (sum + (last - first) / 2) / (last - first);
    Serial.print("screen:");
    Serial.print(bar_px);
    Serial.print(",average_dot:");
    Serial.print(dot_height);
    Serial.println(",bottom:0,top:64");
  }
}
