module.exports = {
  testEnvironment: 'node',
  // Global lookups inside Jest's VM context are slow. Injecting these two as
  // locals makes the numeric tests several times faster.
  sandboxInjectedGlobals: ['Math', 'Number'],
  modulePathIgnorePatterns: ['<rootDir>/output/'],
  testMatch: [
    '<rootDir>/tests/**/*.test.js',
    '<rootDir>/autocal/control/tests/behaviors/**/*.test.mjs',
    '<rootDir>/autocal/control/tests/cli/**/*.test.mjs',
    '<rootDir>/autocal/control/tests/primitives/**/*.test.mjs',
  ],
  transform: {
    '^.+\\.[jt]sx?$': 'babel-jest',
    '^.+\\.mjs$': 'babel-jest',
  },
  // These two packages ship untranspiled ES modules. three/addons lives in three/examples/jsm.
  transformIgnorePatterns: [
    '/node_modules/(?!(@kroxilon/usda-parser|three/examples/jsm)/)'
  ],
};
