// Simple configuration storage utility using localStorage

interface ConfigValues {
  robotAddress: string;
  videoFormat: 'mp4' | 'webm';
  overlayColor: 'white' | 'black' | 'red' | 'purple' | 'blue' | 'green';
  gamepadMappings: Record<number, string>;
  gamepadAxisMappings: Record<string, string>;
  joystickVisualizationOnly: boolean;
  joystickXZOnly: boolean;
  anthropicApiKey: string;
  openaiApiKey: string;
  geminiApiKey: string;
  agentProvider: 'anthropic' | 'openai' | 'gemini';
  agentModel: string;
  // Desktop robot command bar: the page edge it is docked to, and whether its
  // actions stay open
  commandBarDock: CommandBarDock;
  commandBarPinned: boolean;
}

export type CommandBarDock = 'right' | 'bottom' | 'left';

// Default gamepad button mappings
const DEFAULT_GAMEPAD_MAPPINGS: Record<number, string> = {
  0: 'getUp',       // A - Stand up
  1: 'getDown',     // B - Stand down
  2: 'stopMove',    // X - Stop
  3: 'hello',       // Y - Hello gesture
  4: 'lightOff',    // LB - Light off
  5: 'lightOn',     // RB - Light on
  6: 'antiCollisionOff', // LT - Anti-collision off
  7: 'antiCollisionOn',  // RT - Anti-collision on
  8: 'balanceStand',     // Back - Balance stand
  9: 'emergencyOn',      // Start - Emergency stop
};

// Default gamepad axis mappings
const DEFAULT_GAMEPAD_AXIS_MAPPINGS: Record<string, string> = {
  'left': 'movement',   // Left stick controls movement
  'right': 'rotation',  // Right stick controls rotation
};

// Default config values
const DEFAULT_CONFIG: ConfigValues = {
  robotAddress: 'ws://192.168.1.95:9090',
  videoFormat: 'mp4',
  overlayColor: 'white',
  gamepadMappings: DEFAULT_GAMEPAD_MAPPINGS,
  gamepadAxisMappings: DEFAULT_GAMEPAD_AXIS_MAPPINGS,
  joystickVisualizationOnly: false,
  joystickXZOnly: false,
  anthropicApiKey: '',
  openaiApiKey: '',
  geminiApiKey: '',
  agentProvider: 'anthropic',
  agentModel: 'claude-sonnet-5',
  commandBarDock: 'right',
  commandBarPinned: false,
};

/**
 * Gets a configuration value from localStorage
 * @param key The key of the config value to get
 * @returns The stored value, or the default if not found
 */
export function getConfig<K extends keyof ConfigValues>(key: K): ConfigValues[K] {
  if (typeof window === 'undefined') return DEFAULT_CONFIG[key];
  
  try {
    const storedValue = localStorage.getItem(`robotics_config_${key}`);
    if (storedValue === null) return DEFAULT_CONFIG[key];
    
    // Parse the stored value
    const parsed = JSON.parse(storedValue);
    
    // Handle each config key separately with proper type checking
    switch (key) {
      case 'videoFormat':
        // Check if the value is a valid video format
        if (parsed === 'mp4' || parsed === 'webm') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.videoFormat as ConfigValues[K];
        
      case 'robotAddress':
        // Basic validation for robot address
        if (typeof parsed === 'string' && (
          parsed.startsWith('ws://') || 
          parsed.startsWith('wss://') || 
          parsed.startsWith('http://') || 
          parsed.startsWith('https://') ||
          /^[0-9\.]+$/.test(parsed) || // IP without protocol
          parsed.includes('.') // domain without protocol
        )) {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.robotAddress as ConfigValues[K];
        
      case 'overlayColor':
        // Check if the value is a valid overlay color
        if (
          parsed === 'white' ||
          parsed === 'black' ||
          parsed === 'red' ||
          parsed === 'purple' ||
          parsed === 'blue' ||
          parsed === 'green'
        ) {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.overlayColor as ConfigValues[K];

      case 'gamepadMappings':
        // Validate gamepad mappings object
        if (typeof parsed === 'object' && parsed !== null) {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.gamepadMappings as ConfigValues[K];

      case 'gamepadAxisMappings':
        // Validate gamepad axis mappings object
        if (typeof parsed === 'object' && parsed !== null) {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.gamepadAxisMappings as ConfigValues[K];

      case 'joystickVisualizationOnly':
        // Validate boolean value
        if (typeof parsed === 'boolean') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.joystickVisualizationOnly as ConfigValues[K];

      case 'joystickXZOnly':
        if (typeof parsed === 'boolean') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.joystickXZOnly as ConfigValues[K];

      case 'commandBarDock':
        if (parsed === 'right' || parsed === 'bottom' || parsed === 'left') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.commandBarDock as ConfigValues[K];

      case 'commandBarPinned':
        if (typeof parsed === 'boolean') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.commandBarPinned as ConfigValues[K];

      case 'anthropicApiKey':
      case 'openaiApiKey':
      case 'geminiApiKey':
      case 'agentModel':
        if (typeof parsed === 'string') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG[key] as ConfigValues[K];

      case 'agentProvider':
        if (parsed === 'anthropic' || parsed === 'openai' || parsed === 'gemini') {
          return parsed as ConfigValues[K];
        }
        return DEFAULT_CONFIG.agentProvider as ConfigValues[K];

      default:
        return parsed as ConfigValues[K];
    }
  } catch (error) {
    console.error(`Error retrieving config ${key}:`, error);
    return DEFAULT_CONFIG[key];
  }
}

/**
 * Sets a configuration value in localStorage
 * @param key The key of the config value to set
 * @param value The value to store
 */
export function setConfig<K extends keyof ConfigValues>(key: K, value: ConfigValues[K]): void {
  if (typeof window === 'undefined') return;
  
  try {
    localStorage.setItem(`robotics_config_${key}`, JSON.stringify(value));
  } catch (error) {
    console.error(`Error saving config ${key}:`, error);
  }
}

/**
 * Gets all configuration values
 * @returns All config values, with defaults applied for missing values
 */
export function getAllConfig(): ConfigValues {
  if (typeof window === 'undefined') return DEFAULT_CONFIG;

  const config: ConfigValues = {
    robotAddress: getConfig('robotAddress'),
    videoFormat: getConfig('videoFormat'),
    overlayColor: getConfig('overlayColor'),
    gamepadMappings: getConfig('gamepadMappings'),
    gamepadAxisMappings: getConfig('gamepadAxisMappings'),
    joystickVisualizationOnly: getConfig('joystickVisualizationOnly'),
    joystickXZOnly: getConfig('joystickXZOnly'),
    anthropicApiKey: getConfig('anthropicApiKey'),
    openaiApiKey: getConfig('openaiApiKey'),
    geminiApiKey: getConfig('geminiApiKey'),
    agentProvider: getConfig('agentProvider'),
    agentModel: getConfig('agentModel'),
    commandBarDock: getConfig('commandBarDock'),
    commandBarPinned: getConfig('commandBarPinned'),
  };

  return config;
}