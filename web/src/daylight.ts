// The light of one moment at one place, worked out from what is in the air.
// docs/street_conditions.md says why. Directions: x east, y north, z up.

export type Vec3 = readonly [number, number, number];
/** Red, green and blue, about 680, 550 and 440 nm. */
export type Light = readonly [number, number, number];

export interface Weather {
  latitudeDeg: number;
  longitudeDeg: number;
  /** The clocks there, ahead of UTC. */
  clockH: number;
  dayOfYear: number;
  hour: number;
  /** 0 to 1. Damp swells the dust in the air, and the sky pales. */
  humidity: number;
  /** 0 to 1: how much of the sky is cloud. */
  cloud: number;
}

const TOKYO = { latitudeDeg: 35.7, longitudeDeg: 139.7, clockH: 9 };
export const CLOUDY_DAY: Weather = { ...TOKYO, dayOfYear: 290, hour: 11, humidity: 0.75, cloud: 1 };
export const FAIR_DAY: Weather = { ...TOKYO, dayOfYear: 262, hour: 10, humidity: 0.55, cloud: 0.25 };

export const WEATHERS = { fair: FAIR_DAY, cloudy: CLOUDY_DAY };
export type WeatherName = keyof typeof WEATHERS;

const RADIAN = Math.PI / 180;

export function sunDirection(weather: Weather): Vec3 {
  const year = (2 * Math.PI * (weather.dayOfYear - 81)) / 365;
  const declination = 23.45 * RADIAN * Math.sin(year);
  const clockAheadMin = 9.87 * Math.sin(2 * year) - 7.53 * Math.cos(year) - 1.5 * Math.sin(year);
  const solarHour = weather.hour + clockAheadMin / 60 + weather.longitudeDeg / 15 - weather.clockH;
  const turned = 15 * RADIAN * (solarHour - 12);
  const latitude = weather.latitudeDeg * RADIAN;
  return [
    -Math.cos(declination) * Math.sin(turned),
    Math.sin(declination) * Math.cos(latitude) - Math.cos(declination) * Math.cos(turned) * Math.sin(latitude),
    Math.sin(declination) * Math.sin(latitude) + Math.cos(declination) * Math.cos(turned) * Math.cos(latitude)
  ];
}

const EARTH_KM = 6371;
const TOP_KM = 60;
const AIR_PER_KM: Light = [0.0058, 0.0135, 0.0331];
const AIR_HEIGHT_KM = 8;
const DUST_HEIGHT_KM = 1.3;
// How far a black hill can be told from the sky, in dry air over a city.
const DRY_SIGHT_KM = 38;
const DUST_KEPT = 0.94;
const OZONE_PER_KM: Light = [0.00065, 0.00188, 0.000085];

const each = (make: (channel: number) => number): Light => [make(0), make(1), make(2)];

export function dustPerKm(humidity: number): Light {
  const swollen = (1 - Math.min(0.97, humidity)) ** -0.5;
  // Swollen drops scatter all colours more alike, so damp haze is white and dry haze blue.
  const slope = 1.4 - 0.7 * humidity;
  const green = (3.9 / DRY_SIGHT_KM) * swollen;
  return each((channel) => green * ([680, 550, 440][channel] / 550) ** -slope);
}

function heightKm(from: Vec3, toward: Vec3, wayKm: number): number {
  const up = from[2] + EARTH_KM;
  return Math.hypot(toward[0] * wayKm, toward[1] * wayKm, up + toward[2] * wayKm) - EARTH_KM;
}

/** Air, dust and ozone passed through, each as its length at ground density. */
function passed(fromKm: number, rise: number): Vec3 {
  const up = EARTH_KM + fromKm;
  const dip = up * up * (rise * rise - 1);
  if (rise < 0 && dip + EARTH_KM ** 2 > 0) return [Infinity, Infinity, Infinity];
  const wayKm = -up * rise + Math.sqrt(dip + (EARTH_KM + TOP_KM) ** 2);
  const steps = 14;
  let [air, dust, ozone] = [0, 0, 0];
  for (let step = 0; step < steps; step += 1) {
    // Short steps first, where the air is thick.
    const [a, b] = [(step / steps) ** 2 * wayKm, ((step + 1) / steps) ** 2 * wayKm];
    const middle = (a + b) / 2;
    const high = Math.sqrt(up * up + middle * middle + 2 * up * middle * rise) - EARTH_KM;
    air += Math.exp(-high / AIR_HEIGHT_KM) * (b - a);
    dust += Math.exp(-high / DUST_HEIGHT_KM) * (b - a);
    ozone += Math.max(0, 1 - Math.abs(high - 25) / 15) * (b - a);
  }
  return [air, dust, ozone];
}

const left = (through: Vec3, dust: Light): Light => each((channel) =>
  Math.exp(-through[0] * AIR_PER_KM[channel] - through[1] * dust[channel] - through[2] * OZONE_PER_KM[channel]));

export interface ClearSky {
  sun: Vec3;
  /** On a face turned to the sun, of 1 above the air. */
  beam: Light;
  /** Seen in one direction, of the same 1. */
  seen(direction: Vec3): Light;
  /** From the whole sky on level ground. */
  skylight: Light;
  /** All round, just above the horizon. */
  horizon: Light;
}

export function clearSky(weather: Weather): ClearSky {
  const sun = sunDirection(weather);
  const dust = dustPerKm(weather.humidity);
  const forward = 0.7 + 0.08 * weather.humidity;
  const beam = sun[2] > 0 ? left(passed(0, sun[2]), dust) : each(() => 0);

  const seen = (direction: Vec3): Light => {
    const rise = Math.max(direction[2], 0.004);
    const flat = Math.sqrt(1 - rise * rise) / Math.max(1e-6, Math.hypot(direction[0], direction[1]));
    const toward: Vec3 = [direction[0] * flat, direction[1] * flat, rise];
    const turn = toward[0] * sun[0] + toward[1] * sun[1] + toward[2] * sun[2];
    const airPhase = (3 / (16 * Math.PI)) * (1 + turn * turn);
    const dustPhase = (1 - forward ** 2) / (4 * Math.PI * (1 + forward ** 2 - 2 * forward * turn) ** 1.5);
    const wayKm = -EARTH_KM * rise + Math.sqrt((EARTH_KM * rise) ** 2 + 2 * EARTH_KM * TOP_KM + TOP_KM ** 2);
    const steps = 24;
    const sum = [0, 0, 0];
    const through = [0, 0, 0];
    for (let step = 0; step < steps; step += 1) {
      const [a, b] = [(step / steps) ** 2.5 * wayKm, ((step + 1) / steps) ** 2.5 * wayKm];
      const high = heightKm([0, 0, 0], toward, (a + b) / 2);
      const air = Math.exp(-high / AIR_HEIGHT_KM) * (b - a);
      const haze = Math.exp(-high / DUST_HEIGHT_KM) * (b - a);
      const ozone = Math.max(0, 1 - Math.abs(high - 25) / 15) * (b - a);
      const lit = left(passed(high, sun[2]), dust);
      for (let channel = 0; channel < 3; channel += 1) {
        const thick = air * AIR_PER_KM[channel] + haze * dust[channel] + ozone * OZONE_PER_KM[channel];
        const kept = (1 - Math.exp(-thick)) / Math.max(thick, 1e-9);
        const airlight = air * AIR_PER_KM[channel];
        const dustlight = haze * dust[channel] * DUST_KEPT;
        // Light scattered more than once comes from all round.
        const again = 0.078 * Math.max(0.15, sun[2]) ** 0.5;
        sum[channel] += Math.exp(-through[channel]) * kept *
          (lit[channel] * (airlight * airPhase + dustlight * dustPhase) + (airlight + dustlight) * again);
        through[channel] += thick;
      }
    }
    return each((channel) => sum[channel]);
  };

  const skylight = [0, 0, 0];
  const horizon = [0, 0, 0];
  const [rows, columns] = [8, 16];
  for (let column = 0; column < columns; column += 1) {
    const bearing = (2 * Math.PI * (column + 0.5)) / columns;
    const at = (rise: number): Light =>
      seen([Math.cos(bearing) * Math.sqrt(1 - rise * rise), Math.sin(bearing) * Math.sqrt(1 - rise * rise), rise]);
    const low = at(0.02);
    low.forEach((light, channel) => { horizon[channel] += light / columns; });
    for (let row = 0; row < rows; row += 1) {
      const rise = (row + 0.5) / rows;
      at(rise).forEach((light, channel) => {
        skylight[channel] += light * rise * ((2 * Math.PI) / (rows * columns));
      });
    }
  }
  return { sun, beam, seen, skylight: each((channel) => skylight[channel]), horizon: each((channel) => horizon[channel]) };
}
