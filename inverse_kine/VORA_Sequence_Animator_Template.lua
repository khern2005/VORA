-- VORA Stage 7.1 MULTI-OBJECT SEQUENCE ANIMATOR (SIMULATION ONLY)
-- Insert into exactly one non-threaded simulation script, with others disabled.
-- Markers are decorative; there is no mass, finger collision or grip sensing.
local TIMELINE_PATH = __TIMELINE_PATH__
local PICKUPS = __OBJECT_POINTS__
local JOINT_NAMES={'J1_base','J2_shoulder','J3_elbow','J4_wrist','J5_wrist_servo'}
local sim,joints,rows,markers,tcp,base,idx,processed,t0

local function readTimeline(path)
    local f,err=io.open(path,'r')
    assert(f, 'Cannot open VORA sequence timeline '..tostring(path)..': '..tostring(err))
    local result,lineno={},0
    for line in f:lines() do
        lineno=lineno+1
        if lineno>1 and line:match('%S') then
            local cols={}
            for v in (line..','):gmatch('(.-),') do cols[#cols+1]=v end
            assert(#cols==9,'Invalid 9-column timeline line '..lineno)
            local row={t=tonumber(cols[1]),phase=cols[2],action=cols[3],q={},job=cols[9]}
            assert(row.t,'Invalid time, line '..lineno)
            for i=1,5 do row.q[i]=tonumber(cols[i+3]); assert(row.q[i], 'Invalid joint angle, line '..lineno) end
            if #result>0 then assert(row.t>=result[#result].t,'Nonmonotonic time, line '..lineno) end
            result[#result+1]=row
        end
    end
    f:close()
    assert(#result>1,'Timeline empty')
    return result
end

local function processEvent(row)
    local marker=markers[row.job]
    if row.action=='CLOSE' then
        if marker then sim.setObjectParent(marker,tcp,true) end
        print('VORA sim task '..row.job..' GRASP marker')
    elseif row.action=='OPEN' then
        if marker then sim.setObjectParent(marker,base,true) end
        print('VORA sim task '..row.job..' RELEASE marker')
    elseif row.action=='DONE' then
        local p=sim.getObjectPosition(tcp,base)
        print(string.format('VORA sim task %s DONE: TCP=(%.1f,%.1f,%.1f) mm',row.job,p[1]*1000,p[2]*1000,p[3]*1000))
    end
end

function sysCall_init()
    sim=require('sim')
    rows=readTimeline(TIMELINE_PATH)
    joints={}
    for i,n in ipairs(JOINT_NAMES) do joints[i]=sim.getObject('/'..n) end
    tcp=sim.getObject('/VORA_TCP'); base=sim.getObject('/VORA_base')
    markers={}
    for k,xyz in pairs(PICKUPS) do
        local marker=sim.createDummy(0.03)
        sim.setObjectParent(marker,base,true)
        sim.setObjectPosition(marker,xyz,base)
        markers[k]=marker
    end
    for i,q in ipairs(rows[1].q) do sim.setJointPosition(joints[i],math.rad(q)) end
    idx=1; processed=0; t0=sim.getSimulationTime()
    print(string.format('VORA sequence: %d rows, %.1f seconds, %d object markers',#rows,rows[#rows].t,(function() local n=0 for _ in pairs(markers) do n=n+1 end return n end)()))
end

function sysCall_actuation()
    local t=math.max(0,sim.getSimulationTime()-t0)
    while idx<#rows-1 and t>rows[idx+1].t do idx=idx+1 end
    local a,b=rows[idx],rows[math.min(idx+1,#rows)]
    local u=0
    if b.t>a.t then u=math.max(0,math.min(1,(t-a.t)/(b.t-a.t))) end
    for i=1,5 do sim.setJointPosition(joints[i],math.rad(a.q[i]+u*(b.q[i]-a.q[i]))) end
    while processed<#rows and rows[processed+1].t<=t+1e-8 do
        processed=processed+1
        processEvent(rows[processed])
    end
end

function sysCall_cleanup()
    if markers then
        for _,marker in pairs(markers) do sim.removeObject(marker) end
    end
end
