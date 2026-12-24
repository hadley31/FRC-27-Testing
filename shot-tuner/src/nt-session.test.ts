import { describe, expect, test } from 'bun:test';

import { profileName } from './nt-session';

describe('profileName', () => {
  const NAME = '/Tuning/ShotProfile/Scoring';

  test('takes the name as the robot code writes it', () => {
    expect(profileName('Tuning/ShotProfile/Scoring')).toBe(NAME);
    expect(profileName(NAME)).toBe(NAME);
    expect(profileName(`${NAME}/`)).toBe(NAME);
  });

  test('takes a full topic path copied out of AdvantageScope', () => {
    expect(profileName(`/Tunables${NAME}`)).toBe(NAME);
    expect(profileName(`/AdvantageKit/RealOutputs${NAME}`)).toBe(NAME);
  });

  test('still understands the default this page used to save', () => {
    expect(profileName(`/AdvantageKit/NetworkInputs${NAME}`)).toBe(NAME);
  });

  test('leaves a name that only resembles a prefix alone', () => {
    expect(profileName('/TunablesOld/Scoring')).toBe('/TunablesOld/Scoring');
  });
});
