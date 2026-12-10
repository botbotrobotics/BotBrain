'use client';
import React, { useState } from 'react';
import Popup from './ui/popup';
import { useHeader } from '../contexts/HeaderContext';
import Chat from './chat';
import AgentModelSelector from './chat/AgentModelSelector';
import { ConfirmationDialog } from './ui/confirmation-dialog';
export default function PopupsContainer() {
    const { chatPopupOpen, setChatPopupOpen } = useHeader();
    return (<>
      <Popup isOpen={chatPopupOpen} onClose={() => setChatPopupOpen(!chatPopupOpen)} title={<div className="flex items-center justify-between w-full">
            <span>Chat</span>
            <div className="flex items-center space-x-3 mr-4">
              <AgentModelSelector />
              
            </div>
          </div>} className="w-[30rem] h-[35rem]" customContentClasses="w-full h-[32.25rem] flex flex-col justify-end">
        <Chat/>
      </Popup>
      <ConfirmationDialog />
    </>);
}
