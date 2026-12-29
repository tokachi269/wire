import { describe, expect, it } from "vitest";
import { clearSky, dustPerKm, FAIR_DAY, sunDirection, type Weather } from "../src/daylight";

const highDeg = (weather: Weather) => (Math.asin(sunDirection(weather)[2]) * 180) / Math.PI;
const highestDeg = (dayOfYear: number, latitudeDeg = 35.7) =>
  Math.max(...Array.from({ length: 241 }, (_, step) =>
    highDeg({ ...FAIR_DAY, latitudeDeg, dayOfYear, hour: 10 + step / 60 })));

describe("where the sun stands", () => {
  it("climbs to 90 degrees less the latitude, give or take the season", () => {
    expect(highestDeg(81)).toBeCloseTo(54.3, 0);
    expect(highestDeg(172)).toBeCloseTo(77.7, 0);
    expect(highestDeg(355)).toBeCloseTo(30.9, 0);
    expect(highestDeg(172, 43.1)).toBeCloseTo(70.4, 0);
  });

  it("passes from east through south to west", () => {
    const [morning, noon, evening] = [8, 11.7, 16].map((hour) => sunDirection({ ...FAIR_DAY, hour }));
    expect(morning[0]).toBeGreaterThan(0.5);
    expect(noon[1]).toBeLessThan(-0.5);
    expect(evening[0]).toBeLessThan(-0.5);
  });

  it("crosses south before noon by the clock in Tokyo, which lies east of the clock's own meridian", () => {
    const hours = Array.from({ length: 121 }, (_, step) => 11 + step / 60);
    const crossed = hours.find((hour) => sunDirection({ ...FAIR_DAY, dayOfYear: 105, hour })[0] < 0)!;
    expect(crossed).toBeGreaterThan(11.6);
    expect(crossed).toBeLessThan(11.75);
  });
});

describe("the light of a clear sky", () => {
  it("leaves shade bluer than sunlight", () => {
    const { beam, skylight } = clearSky(FAIR_DAY);
    expect(skylight[2] / skylight[0]).toBeGreaterThan(1.5 * (beam[2] / beam[0]));
  });

  it("pales the sky and shortens the view as the air grows damp", () => {
    const [dry, damp] = [0.3, 0.9].map((humidity) => ({ ...FAIR_DAY, humidity }));
    const overhead = [dry, damp].map((weather) => clearSky(weather).seen([0, 0.5, 0.866]));
    expect(overhead[1][2] / overhead[1][0]).toBeLessThan(overhead[0][2] / overhead[0][0]);
    expect(dustPerKm(damp.humidity)[1]).toBeGreaterThan(1.5 * dustPerKm(dry.humidity)[1]);
  });

  it("reddens the sun as it sinks, and stays finite once it has set", () => {
    const [day, dusk, night] = [12, 17, 21].map((hour) => clearSky({ ...FAIR_DAY, hour }));
    expect(dusk.beam[2] / dusk.beam[0]).toBeLessThan(day.beam[2] / day.beam[0]);
    expect(night.beam).toEqual([0, 0, 0]);
    expect([...night.skylight, ...night.horizon].every(Number.isFinite)).toBe(true);
  });
});
