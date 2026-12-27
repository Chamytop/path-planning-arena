import './ui/styles.css';
import './ui/landing.css';
import { LandingPage } from './ui/landingPage';

const root = document.getElementById('app');
if (!root) {
  throw new Error('Root element #app not found.');
}

new LandingPage(root);
