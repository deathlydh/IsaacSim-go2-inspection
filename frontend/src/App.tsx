import React from 'react';
import { DemoDrawer } from './components/DemoDrawer';
import { LightboxModal } from './components/LightboxModal';
import { Sidebar } from './components/Sidebar';
import { ToastContainer } from './components/ToastContainer';
import { TopBar } from './components/TopBar';
import { AppProvider, useApp } from './context/AppContext';
import { ActiveMissionView } from './views/ActiveMissionView';
import { InstrumentHistoryView } from './views/InstrumentHistoryView';
import { MapView } from './views/MapView';
import { MissionEditorView } from './views/MissionEditorView';
import { OverviewView } from './views/OverviewView';
import { ReportsView } from './views/ReportsView';
import { ResultsView } from './views/ResultsView';
import { SettingsView } from './views/SettingsView';

const MissionControlShell: React.FC = () => {
  const { activeView } = useApp();

  const renderView = () => {
    switch (activeView) {
      case 'overview':
        return <OverviewView />;
      case 'map':
        return <MapView />;
      case 'editor':
        return <MissionEditorView />;
      case 'mission':
        return <ActiveMissionView />;
      case 'results':
        return <ResultsView />;
      case 'history':
        return <InstrumentHistoryView />;
      case 'reports':
        return <ReportsView />;
      case 'settings':
        return <SettingsView />;
      default:
        return <OverviewView />;
    }
  };

  return (
    <div className="h-screen w-screen overflow-hidden flex flex-col bg-[#090D16] text-slate-100">
      <TopBar />
      <div className="flex-1 min-h-0 flex overflow-hidden">
        <Sidebar />
        <main className="flex-1 min-w-0 overflow-y-auto px-4 lg:px-5 py-4 scada-grid-bg">
          <div className="max-w-[1680px] mx-auto">{renderView()}</div>
        </main>
      </div>
      <DemoDrawer />
      <LightboxModal />
      <ToastContainer />
    </div>
  );
};

export const App: React.FC = () => {
  return (
    <AppProvider>
      <MissionControlShell />
    </AppProvider>
  );
};

export default App;
