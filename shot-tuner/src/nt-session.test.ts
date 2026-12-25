import { describe, expect, test } from 'bun:test';

import { profileName } from './nt-session';

describe('profileName', () => {
  const NAME = '/ShotProfile/Scoring';

  test('takes the name as the robot code writes it', () => {
    expect(profileName('ShotProfile/Scoring')).toBe(NAME);
    expect(profileName(NAME)).toBe(NAME);
    expect(profileName(`${NAME}/`)).toBe(NAME);
  });

  test('takes a full topic path copied out of AdvantageScope', () => {
    expect(profileName(`/Tunables${NAME}`)).toBe(NAME);
    expect(profileName(`/AdvantageKit/RealOutputs${NAME}`)).toBe(NAME);
  });

  test('still understands the defaults this page used to save', () => {
    expect(profileName(`/AdvantageKit/NetworkInputs/Tuning${NAME}`)).toBe(NAME);
    expect(profileName(`/Tuning${NAME}`)).toBe(NAME);
  });

  test('leaves a name that only resembles a prefix alone', () => {
    expect(profileName('/TunablesOld/Scoring')).toBe('/TunablesOld/Scoring');
  });
});
